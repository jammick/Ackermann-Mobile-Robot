#!/usr/bin/env python3
"""
mic_asr_node.py - 麦克风 ASR 节点 (VAD + 云端ASR + TTS互斥)

核心设计:
  - AEC 正常时允许近端人声打断 TTS，降级时保持麦克风和扬声器互斥
  - 连续采集: 20 ms 音频帧，经 WebRTC VAD 后立即送入流式 ASR
  - 一句话 = 一次ASR = 一次LLM，不会重复触发
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String

import subprocess
import shutil
import struct
import time
import threading
import json
import uuid
import gzip
import ssl
import os
import signal
from collections import deque

try:
    import websocket
    HAS_WS = True
except ImportError:
    HAS_WS = False

try:
    import webrtcvad
    HAS_WEBRTC_VAD = True
except ImportError:
    HAS_WEBRTC_VAD = False

# ==================== 火山引擎 ASR 协议 ====================
def _build_frame(msg_type, flags, serial, compress, payload, sequence=None):
    hdr = bytes([0x11, ((msg_type << 4) | flags), ((serial << 4) | compress), 0x00])
    # Async ASR uses a signed per-frame sequence. The final frame must carry
    # a negative sequence, otherwise bigmodel_async may keep the utterance
    # open and never emit a final result.
    sequence_part = b''
    if flags & 0x01:
        if sequence is None:
            raise ValueError('sequence is required for sequenced ASR frames')
        sequence_part = struct.pack('>i', int(sequence))
    return hdr + sequence_part + struct.pack('>I', len(payload)) + payload

def _build_full_request(async_mode=False):
    request = {
        "model_name": "bigmodel", "enable_itn": True,
        "enable_punc": True, "enable_ddc": False, "result_type": "full",
    }
    if async_mode:
        # The optimized bidirectional endpoint needs server-side utterance
        # finalization and interim text. These fields are ignored by the
        # legacy duration endpoint, so keep the two protocols separate.
        request.update({
            "enable_nonstream": True,
            "enable_accelerate_text": True,
            "show_utterances": True,
            "end_window_size": 600,
            "force_to_speech_time": 800,
        })
    payload = json.dumps({
        "user": {"uid": "r3plus"},
        "audio": {"format": "pcm", "codec": "raw", "rate": 16000,
                  "bits": 16, "channel": 1, "language": "zh-CN"},
        "request": request,
    }).encode()
    return _build_frame(1, 0, 1, 1, gzip.compress(payload))

def _build_audio_frame(pcm_chunk, is_last=False, sequence=None):
    if sequence is None:
        flags = 2 if is_last else 0
    else:
        flags = 3 if is_last else 1
    return _build_frame(
        2, flags, 0, 1, gzip.compress(pcm_chunk), sequence=sequence)


def _response_text(payload):
    """Read both legacy text and optimized async utterance result shapes."""
    if not isinstance(payload, dict):
        return ''
    result = payload.get('result', payload)
    if not isinstance(result, dict):
        return ''
    for key in ('text', 'voice_text_str', 'utterance_text'):
        value = str(result.get(key) or '').strip()
        if value:
            return value
    utterances = result.get('utterances') or result.get('segments') or []
    if isinstance(utterances, dict):
        utterances = [utterances]
    if isinstance(utterances, list):
        values = []
        for utterance in utterances:
            if not isinstance(utterance, dict):
                continue
            value = str(
                utterance.get('text') or utterance.get('voice_text_str') or
                utterance.get('utterance_text') or '').strip()
            if value:
                values.append(value)
        if values:
            return values[-1]
    return ''

def _parse_response(raw_bytes):
    if len(raw_bytes) < 4:
        return None, False
    msg_type = (raw_bytes[1] >> 4) & 0xF
    flags = raw_bytes[1] & 0xF
    compress = raw_bytes[2] & 0xF
    is_last = bool(flags & 0x02)
    off = 4
    if flags & 0x01:
        off += 4
    if msg_type == 0xF:
        ec = struct.unpack('>I', raw_bytes[off:off+4])[0] if len(raw_bytes) >= off+4 else 0
        off += 4
        es = struct.unpack('>I', raw_bytes[off:off+4])[0] if len(raw_bytes) >= off+4 else 0
        off += 4
        em = raw_bytes[off:off+es].decode(errors='replace') if es and len(raw_bytes) >= off+es else 'err'
        return {"error": True, "code": ec, "message": em}, is_last
    if len(raw_bytes) < off + 4:
        return None, is_last
    sz = struct.unpack('>I', raw_bytes[off:off+4])[0]
    off += 4
    if len(raw_bytes) < off + sz:
        return None, is_last
    pld = raw_bytes[off:off+sz]
    if compress == 1:
        try:
            pld = gzip.decompress(pld)
        except:
            pass
    try:
        return json.loads(pld.decode()), is_last
    except:
        return None, is_last

# `bigmodel_async` accepts audio while it is being captured and can return
# interim hypotheses.  The duration endpoint remains as a compatibility
# fallback for accounts that have not enabled the bidirectional capability.
ASR_STREAM_URL = "wss://openspeech.bytedance.com/api/v3/sauc/bigmodel_async"
ASR_URL = "wss://openspeech.bytedance.com/api/v3/sauc/bigmodel_nostream"
ASR_RES = "volc.seedasr.sauc.duration"
FRAME_MS = 20
FRAME_SAMPLES = 320
FRAME_BYTES = 640

class WebSocketASR:
    def __init__(self, api_key, timeout=15.0):
        self._key = api_key
        self._timeout = timeout

    def recognize(self, pcm_data):
        headers = {
            "X-Api-Key": self._key,
            "X-Api-Resource-Id": ASR_RES,
            "X-Api-Request-Id": str(uuid.uuid4()),
            "X-Api-Connect-Id": str(uuid.uuid4()),
            "X-Api-Sequence": "-1",
        }
        ws = websocket.create_connection(
            ASR_URL, header=headers, timeout=self._timeout,
            sslopt={"cert_reqs": ssl.CERT_NONE}
        )
        try:
            ws.send_binary(_build_full_request())
            for off in range(0, len(pcm_data), FRAME_BYTES):
                is_last = off + FRAME_BYTES >= len(pcm_data)
                ws.send_binary(_build_audio_frame(pcm_data[off:off+FRAME_BYTES], is_last))
            text = ""
            while True:
                try:
                    raw = ws.recv()
                    r, is_last = _parse_response(raw)
                    if r:
                        if r.get("error"):
                            raise RuntimeError(f"ASR error: {r.get('message', '')[:200]}")
                        chunk_text = _response_text(r)
                        if chunk_text:
                            text = chunk_text
                    if is_last:
                        break
                except websocket.WebSocketTimeoutException:
                    break
                except websocket.WebSocketConnectionClosedException:
                    break
            return text or None
        finally:
            try:
                ws.close()
            except:
                pass


class StreamingWebSocketASR:
    """Small, protocol-compatible streaming ASR client.

    We deliberately keep this separate from the existing duration client:
    an account without `bigmodel_async` must still be able to use speech.
    Partial hypotheses are status-only; only a final sentence is allowed
    into the robot command and conversation paths.
    """

    def __init__(self, api_key, timeout=15.0, on_partial=None):
        self._key = api_key
        self._timeout = timeout
        self._on_partial = on_partial
        self._ws = None
        self._receiver = None
        self._done = threading.Event()
        self._lock = threading.Lock()
        self._final_text = ''
        self._last_text_at = 0.0
        self._error = None
        self._sequence = 1

    def start(self):
        headers = {
            "X-Api-Key": self._key,
            "X-Api-Resource-Id": ASR_RES,
            "X-Api-Request-Id": str(uuid.uuid4()),
            "X-Api-Connect-Id": str(uuid.uuid4()),
            "X-Api-Sequence": "-1",
        }
        self._ws = websocket.create_connection(
            ASR_STREAM_URL, header=headers, timeout=min(self._timeout, 8.0),
            sslopt={"cert_reqs": ssl.CERT_NONE})
        self._ws.settimeout(0.5)
        self._ws.send_binary(_build_full_request(async_mode=True))
        self._receiver = threading.Thread(target=self._receive_loop, daemon=True)
        self._receiver.start()

    def send_audio(self, pcm_chunk):
        with self._lock:
            if self._ws is None:
                raise RuntimeError('streaming ASR is not connected')
            self._ws.send_binary(_build_audio_frame(
                pcm_chunk, False, sequence=self._sequence))
            self._sequence += 1

    def finish(self, timeout=5.0):
        with self._lock:
            if self._ws is not None:
                self._ws.send_binary(_build_audio_frame(
                    b'', True, sequence=-1))
        # A partial result at the utterance boundary is already adequate for
        # a local command. Give the service a short chance to upgrade it, but
        # do not hold the robot behind a missing terminal packet.
        deadline = time.monotonic() + max(0.2, timeout)
        while time.monotonic() < deadline and not self._done.is_set():
            if (self._final_text and self._last_text_at and
                    time.monotonic() - self._last_text_at >= 0.18):
                break
            self._done.wait(0.05)
        self.close()
        if self._error:
            raise self._error
        return self._final_text.strip() or None

    def close(self):
        with self._lock:
            ws, self._ws = self._ws, None
        if ws is not None:
            try:
                ws.close()
            except Exception:
                pass

    def _receive_loop(self):
        try:
            while not self._done.is_set():
                try:
                    raw = self._ws.recv()
                except websocket.WebSocketTimeoutException:
                    continue
                except websocket.WebSocketConnectionClosedException:
                    break
                result, is_last = _parse_response(raw)
                if result:
                    if result.get('error'):
                        raise RuntimeError(
                            'ASR streaming error: ' +
                            str(result.get('message') or 'unknown')[:200])
                    text = _response_text(result)
                    if text:
                        self._final_text = text
                        self._last_text_at = time.monotonic()
                        if not is_last and self._on_partial is not None:
                            self._on_partial(text)
                if is_last:
                    break
        except Exception as exc:
            self._error = exc
        finally:
            self._done.set()

# ==================== ROS2 节点 ====================
class MicASRNode(Node):
    """VAD + 云端 ASR + TTS 互斥

    AEC 正常时支持播放中打断，降级时在 TTS 播放期间停止录音。
    连续 VAD 检测说话开始/结束，优先走流式云端 ASR。
    """

    def __init__(self):
        super().__init__('mic_asr')

        self.declare_parameter('mic_device', 'plughw:CARD=Newmine,DEV=0')
        self.declare_parameter('asr_api_key', '')
        self.declare_parameter('asr_backend', 'local_sensevoice')
        self.declare_parameter(
            'local_asr_executable', '/opt/tros/humble/bin/sensevoice_ros2')
        self.declare_parameter(
            'local_asr_model', 'sense-voice-small-fp16.gguf')
        self.declare_parameter('local_asr_language', 'zh')
        self.declare_parameter('local_asr_ready_sec', 7.0)
        self.declare_parameter('local_asr_restart_limit', 2)
        self.declare_parameter('asr_timeout', 8.0)
        self.declare_parameter('asr_streaming_enabled', True)
        self.declare_parameter('asr_streaming_fallback', True)
        # Some accounts accept the async connection but never return a final
        # result. Avoid a multi-second dead wait on every utterance.
        self.declare_parameter('asr_streaming_final_timeout', 0.9)
        # A broken bidirectional endpoint otherwise makes every utterance
        # wait for a missing final packet before uploading it again.
        self.declare_parameter('asr_streaming_disable_after_failures', 1)
        self.declare_parameter('asr_streaming_cooldown_sec', 900.0)
        self.declare_parameter('asr_duration_timeout', 6.0)
        self.declare_parameter('debug_vad', False)

        # VAD 参数
        self.declare_parameter('vad_threshold', 350)       # 动态阈值下限
        self.declare_parameter('vad_threshold_max', 800)   # 动态阈值上限
        self.declare_parameter('vad_noise_multiplier', 1.6)
        self.declare_parameter('vad_silence_sec', 0.45)    # 静音多久认为说话结束
        self.declare_parameter('vad_min_speech_sec', 0.2)  # 允许“嘻嘻”等短唤醒词
        self.declare_parameter('vad_max_speech_sec', 15.0) # 最长说话时长（超时强制发送）
        self.declare_parameter('vad_pre_roll_sec', 0.3)
        self.declare_parameter('vad_aggressiveness', 2)

        self._asr_pub = self.create_publisher(String, '/asr/raw_text', 10)
        self._asr_status_pub = self.create_publisher(String, '/asr_status', 10)
        self._voice_config_ready = False
        self._audio_mode = 'unavailable'
        self._audio_status = {
            'mode': 'unavailable',
            'source': '',
            'message': '正在检测 Newmine 麦克风',
        }
        self._last_capture_error = ''

        # TTS 互斥
        self._tts_active = False
        self._tts_route = 'none'
        self._current_tts_text = ''
        self._tts_done_time = 0.0
        self._tts_resume_delay = 0.8  # Direct playback recovery; AEC resumes immediately.
        # Use the player's real start event so queued speech does not mute the
        # microphone before audio playback actually begins.
        self.create_subscription(String, '/tts_started', self._on_tts_start, 10)
        self.create_subscription(String, '/tts_done', self._on_tts_end, 10)
        self.create_subscription(
            String, '/tts/playback_state',
            self._on_tts_playback_state, 10)
        self.create_subscription(
            String, '/voice/runtime_status', self._on_voice_runtime_status, 10)
        audio_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            String, '/audio/status', self._on_audio_status, audio_qos)

        # 录音控制
        self._stop = threading.Event()
        self._recording = False       # arecord 是否在运行
        self._record_lock = threading.Lock()
        self._asr_busy = False
        self._asr_cooldown = 0.4
        self._last_asr_end = 0.0
        self._streaming_unavailable_until = 0.0
        self._streaming_failures = 0
        self._local_asr_proc = None
        self._local_asr_paused = False
        self._webrtc_vad = None
        if HAS_WEBRTC_VAD:
            try:
                self._webrtc_vad = webrtcvad.Vad(
                    max(0, min(3, int(
                        self.get_parameter('vad_aggressiveness').value))))
            except Exception:
                self._webrtc_vad = None

        requested_backend = str(
            self.get_parameter('asr_backend').value).strip().lower()
        if requested_backend != 'local_sensevoice':
            self.get_logger().warning(
                "Ignoring unsupported ASR backend '%s'; this product uses "
                "local SenseVoice only" % requested_backend)
        backend = 'local_sensevoice'
        self._tts_resume_delay = 0.25
        self._thread = threading.Thread(
            target=self._local_sensevoice_loop, daemon=True)
        self._thread.start()

        self.get_logger().info(
            f"MicASR ready: device={self.get_parameter('mic_device').value}, "
            "backend=%s" % backend
        )
        self._publish_asr_status(
            'starting', '正在加载本地语音识别模型'
            if backend == 'local_sensevoice' else '正在检测 Newmine 麦克风')

    def _publish_asr_status(self, state, message='', error_code='', **extra):
        msg = String()
        payload = {
            'state': str(state),
            'message': str(message),
            'errorCode': str(error_code),
            'audioMode': self._audio_mode,
            'at': int(time.time() * 1000),
        }
        payload.update(extra)
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._asr_status_pub.publish(msg)

    def _on_voice_runtime_status(self, msg):
        try:
            status = json.loads(msg.data or '{}')
            self._voice_config_ready = status.get('configReady') is True
        except Exception:
            pass

    def _on_audio_status(self, msg):
        try:
            status = json.loads(msg.data or '{}')
            if not isinstance(status, dict):
                return
            self._audio_status = status
            self._audio_mode = str(status.get('mode') or 'unavailable')
        except Exception:
            pass

    # ==================== TTS 互斥 ====================
    def _on_tts_start(self, msg):
        """TTS 开始 → 停止录音"""
        self._tts_active = True
        if self._tts_route == 'none':
            self._tts_route = 'direct'
        self._current_tts_text = str(msg.data or '')
        self.get_logger().info("TTS started — stopping mic")

    def _on_tts_end(self, msg):
        """TTS 结束 → 延迟后恢复录音"""
        self._tts_active = False
        if self._audio_mode == 'aec' and self._tts_route == 'aec':
            self._tts_done_time = 0.0
            self.get_logger().info("TTS done — AEC capture remains active")
            self._tts_route = 'none'
            return
        self._tts_done_time = time.monotonic()
        self._tts_route = 'none'
        self.get_logger().info("TTS done — mic resumes in %.1fs" % self._tts_resume_delay)

    def _on_tts_playback_state(self, msg):
        try:
            status = json.loads(msg.data or '{}')
        except Exception:
            return
        state = str(status.get('state') or '')
        route = str(status.get('route') or 'none')
        if status.get('active') is True and state == 'playing':
            self._tts_active = True
            self._tts_route = route
            self._current_tts_text = str(status.get('text') or '')
            return
        if state in ('done', 'failed', 'canceled'):
            self._tts_active = False
            if route != 'aec':
                self._tts_done_time = time.monotonic()
            else:
                self._tts_done_time = 0.0
            self._tts_route = 'none'
            self._current_tts_text = ''

    def _should_record(self):
        """是否应该录音（TTS互斥检查）"""
        if (self._tts_active and
                (self._audio_mode != 'aec' or self._tts_route != 'aec')):
            return False
        if self._tts_done_time > 0 and time.monotonic() - self._tts_done_time < self._tts_resume_delay:
            return False
        return True

    # ==================== 本地 SenseVoice ====================
    def _terminate_local_asr(self):
        proc, self._local_asr_proc = self._local_asr_proc, None
        self._local_asr_paused = False
        if proc is None or proc.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=3.0)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass

    def _set_local_asr_paused(self, paused):
        """Update local-ASR capture state without stopping its ALSA stream.

        ``sensevoice_ros2`` owns the Newmine capture device internally.  A
        SIGSTOP freezes that capture thread while ALSA keeps filling its tiny
        hardware buffer; SIGCONT then produces an overrun and the vendor node
        may never deliver another final transcript.  Keep the stream alive and
        let voice_control reject TTS-period / echo transcripts instead.
        """
        proc = self._local_asr_proc
        if proc is None or proc.poll() is not None or paused == self._local_asr_paused:
            return
        self._local_asr_paused = paused
        self._publish_asr_status(
            'muted' if paused else 'listening',
            '播报中，语音结果将被回声过滤' if paused else '本地语音识别就绪',
            backend='local_sensevoice')

    def _forward_local_asr_output(self, proc, log_path):
        """Forward SenseVoice finals before its built-in wake-word gate.

        The packaged D-Robotics node always recognizes audio, but its ROS
        publisher is guarded by its own ``wakeup_name`` (default: ``你好``).
        Our product wake-up policy lives in voice_control and also supports
        homophones, so consume the vendor's final ``asr msg:`` line and send
        it to the private raw topic.  The normal controller still performs
        wake-word, echo, duplicate and command-safety filtering.
        """
        try:
            with open(log_path, 'a', encoding='utf-8') as log_file:
                for raw_line in iter(proc.stdout.readline, ''):
                    line = str(raw_line or '')
                    log_file.write(line)
                    log_file.flush()
                    marker = 'asr msg:'
                    if marker not in line:
                        continue
                    text = line.split(marker, 1)[1].strip().rstrip(',，').strip()
                    if not text:
                        continue
                    message = String()
                    message.data = json.dumps({
                        'text': text,
                        'backend': 'local_sensevoice',
                        'utteranceId': 'local_%d' % int(time.time() * 1000),
                        'duringTts': bool(self._tts_active),
                        'ttsReference': self._current_tts_text,
                        'audioMode': self._audio_mode,
                    }, ensure_ascii=False)
                    self._asr_pub.publish(message)
                    self._publish_asr_status(
                        'recognizing', '本地语音识别完成',
                        backend='local_sensevoice')
        except Exception as exc:
            if not self._stop.is_set():
                self.get_logger().warning(
                    'SenseVoice output reader stopped: %s' % exc)

    def _configure_local_microphone(self, device):
        """Apply stable Newmine capture gain before the vendor node opens it."""
        if 'Newmine' not in str(device) or not shutil.which('amixer'):
            return
        commands = (
            ['amixer', '-c', 'Newmine', 'sset', 'Mic', '100%', 'cap'],
            ['amixer', '-c', 'Newmine', 'sset', 'Auto Gain Control', 'on'],
        )
        for command in commands:
            try:
                completed = subprocess.run(
                    command, stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                    text=True, timeout=3.0, check=False)
                if completed.returncode != 0:
                    self.get_logger().warning(
                        'Unable to configure Newmine capture: %s' %
                        str(completed.stderr or '').strip()[:160])
            except Exception as exc:
                self.get_logger().warning(
                    'Unable to configure Newmine capture: %s' % exc)

    def _local_sensevoice_loop(self):
        """Run the packaged SenseVoice model without a second audio owner.

        The vendor node publishes its final String directly to /asr/raw_text,
        which the existing voice controller already accepts.  Its ALSA stream
        must stay alive during TTS; voice_control owns the TTS echo gate.
        """
        executable = str(self.get_parameter('local_asr_executable').value)
        if not os.path.isfile(executable):
            fallback = shutil.which('sensevoice_ros2')
            executable = fallback or executable
        if not executable or not os.path.exists(executable):
            self.get_logger().error('SenseVoice executable is unavailable')
            self._publish_asr_status(
                'error', '本地语音模型不可用',
                'local_model_missing', backend='local_sensevoice')
            return

        device = str(self.get_parameter('mic_device').value)
        model = str(self.get_parameter('local_asr_model').value)
        language = str(self.get_parameter('local_asr_language').value)
        ready_after = max(3.0, float(
            self.get_parameter('local_asr_ready_sec').value))
        restart_limit = max(1, int(
            self.get_parameter('local_asr_restart_limit').value))
        failures = 0

        while rclpy.ok() and not self._stop.is_set():
            self._configure_local_microphone(device)
            command = [
                executable, '--ros-args',
                '-p', 'micphone_name:=' + device,
                '-p', 'asr_pub_topic_name:=/asr/raw_text',
                '-p', 'asr_model:=' + model,
                '-p', 'language:=' + language,
                '-p', 'push_wakeup:=0',
            ]
            log_path = '/tmp/r3plus_local_asr.log'
            try:
                proc = subprocess.Popen(
                    command, stdin=subprocess.DEVNULL,
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    text=True, encoding='utf-8', errors='replace',
                    bufsize=1, preexec_fn=os.setsid)
                output_thread = threading.Thread(
                    target=self._forward_local_asr_output,
                    args=(proc, log_path), daemon=True)
                output_thread.start()
            except Exception as exc:
                failures += 1
                self.get_logger().error('SenseVoice launch failed: %s' % exc)
                if failures >= restart_limit:
                    self._publish_asr_status(
                        'error', '本地识别启动失败，正在重试',
                        'local_launch_failed', backend='local_sensevoice')
                time.sleep(min(5.0, 1.0 + failures))
                continue

            self._local_asr_proc = proc
            self._local_asr_paused = False
            started_at, announced_ready = time.monotonic(), False
            self._publish_asr_status(
                'starting', '正在加载本地中文语音模型', backend='local_sensevoice')
            while rclpy.ok() and not self._stop.is_set() and proc.poll() is None:
                should_listen = self._should_record()
                self._set_local_asr_paused(not should_listen)
                if (not announced_ready and should_listen and
                        time.monotonic() - started_at >= ready_after):
                    announced_ready = True
                    failures = 0
                    self._publish_asr_status(
                        'listening', '本地中文语音识别就绪',
                        backend='local_sensevoice')
                time.sleep(0.1)

            unexpected_exit = not self._stop.is_set() and proc.poll() is not None
            self._terminate_local_asr()
            if not unexpected_exit:
                return
            failures += 1
            self.get_logger().warning(
                'SenseVoice exited unexpectedly (attempt %d)' % failures)
            if failures >= restart_limit:
                self._publish_asr_status(
                    'error', '本地识别异常，正在重试',
                    'local_runtime_failed', backend='local_sensevoice')
            time.sleep(min(5.0, 1.0 + failures))

    # ==================== 主循环 ====================
    def _capture_command(self, fallback_device):
        status = dict(self._audio_status)
        mode = str(status.get('mode') or 'unavailable')
        source = str(status.get('source') or '')
        self._audio_mode = mode

        if mode == 'aec' and source == 'r3plus_aec_source' and shutil.which('parec'):
            return [
                'parec', '--device=' + source, '--raw',
                '--format=s16le', '--rate=16000', '--channels=1',
            ]
        if mode in ('strict_wakeup', 'output_error'):
            if source.startswith('alsa_input.') and shutil.which('parec'):
                return [
                    'parec', '--device=' + source, '--raw',
                    '--format=s16le', '--rate=16000', '--channels=1',
                ]
            if shutil.which('arecord'):
                device = source if source.startswith('plughw:') else fallback_device
                return [
                    'arecord', '-D', device, '-f', 'S16_LE',
                    '-r', '16000', '-c', '1',
                ]
        # The retained /audio/status sample may arrive slightly after this
        # node starts.  Do not leave a physically present Newmine microphone
        # idle during that window; an explicit mic_disconnected state still
        # blocks this fallback and keeps the error truthful.
        if mode == 'unavailable' and fallback_device and shutil.which('arecord'):
            return [
                'arecord', '-D', fallback_device, '-f', 'S16_LE',
                '-r', '16000', '-c', '1',
            ]
        return None

    def _is_speech_frame(self, data, rms, threshold):
        """WebRTC VAD is primary; adaptive RMS remains the no-dependency path."""
        energy_speech = rms > threshold
        if self._webrtc_vad is not None:
            try:
                vad_speech = self._webrtc_vad.is_speech(data, 16000)
                # Newmine AGC can make steady room noise look like speech to
                # WebRTC VAD.  Requiring adaptive energy prevents an endless
                # utterance, while the stronger-energy escape keeps short
                # wake words usable when WebRTC rejects a consonant frame.
                return energy_speech and (
                    vad_speech or rms > max(500.0, threshold * 1.8))
            except Exception:
                self._webrtc_vad = None
        return energy_speech

    def _start_streaming_asr(self):
        if (not self.get_parameter('asr_streaming_enabled').value or
                not HAS_WS or not self.get_parameter('asr_api_key').value):
            return None
        if time.monotonic() < self._streaming_unavailable_until:
            return None
        try:
            session = StreamingWebSocketASR(
                self.get_parameter('asr_api_key').value,
                timeout=min(
                    float(self.get_parameter('asr_timeout').value), 2.0),
                on_partial=lambda _text: self._publish_asr_status(
                    'recognizing', '正在识别'))
            session.start()
            return session
        except Exception as exc:
            # Accounts without async ASR are expected to use the duration API.
            self.get_logger().warning(
                'streaming ASR unavailable; using duration fallback: %s' %
                str(exc)[:160])
            self._streaming_unavailable_until = time.monotonic() + 60.0
            return None

    def _note_streaming_failure(self, reason):
        """Circuit-break an async endpoint that is not finalizing results."""
        self._streaming_failures += 1
        limit = max(1, int(self.get_parameter(
            'asr_streaming_disable_after_failures').value))
        if self._streaming_failures < limit:
            return
        cooldown = max(30.0, float(self.get_parameter(
            'asr_streaming_cooldown_sec').value))
        self._streaming_unavailable_until = time.monotonic() + cooldown
        self.get_logger().warning(
            'streaming ASR disabled for %.0fs after %d failed finals: %s' % (
                cooldown, self._streaming_failures, str(reason)[:120]))

    @staticmethod
    def _send_stream_frame(session, data):
        if session is None:
            return None
        try:
            session.send_audio(data)
            return session
        except Exception:
            session.close()
            return None

    def _main_loop(self):
        device = self.get_parameter('mic_device').value
        # Cloud ASR owns the same physical microphone as the local backend;
        # configure it here as well so recognition does not depend on mixer
        # state left behind by an earlier process or reboot.
        self._configure_local_microphone(device)
        vad_threshold_min = float(self.get_parameter('vad_threshold').value)
        vad_threshold_max = float(self.get_parameter('vad_threshold_max').value)
        vad_noise_multiplier = float(
            self.get_parameter('vad_noise_multiplier').value)
        vad_silence_sec = self.get_parameter('vad_silence_sec').value
        vad_min_frames = int(self.get_parameter('vad_min_speech_sec').value * 1000 / FRAME_MS)
        vad_max_frames = int(self.get_parameter('vad_max_speech_sec').value * 1000 / FRAME_MS)
        debug = self.get_parameter('debug_vad').value

        while rclpy.ok() and not self._stop.is_set():
            # 等待可以录音
            while rclpy.ok() and not self._stop.is_set() and not self._should_record():
                time.sleep(0.1)

            # 吨)
            if not rclpy.ok() or self._stop.is_set():
                break

            # Newmine is mandatory. Wait for the manager's hot-plug status
            # instead of silently falling back to a camera microphone.
            capture_command = self._capture_command(device)
            if not capture_command:
                status = dict(self._audio_status)
                error_code = str(status.get('mode') or 'audio_unavailable')
                message = str(status.get('message') or 'Newmine 麦克风未连接')
                error_key = error_code + ':' + message
                if error_key != self._last_capture_error:
                    self._last_capture_error = error_key
                    self._publish_asr_status('error', message, error_code)
                time.sleep(2.0)
                continue

            try:
                proc = subprocess.Popen(
                    capture_command,
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                    bufsize=FRAME_BYTES * 2)
                time.sleep(0.25)
                if proc.poll() is not None:
                    detail = proc.stderr.read().decode(
                        'utf-8', errors='replace').strip()
                    raise RuntimeError(detail or '录音设备打开失败')
                self._recording = True
                self._last_capture_error = ''
                self._publish_asr_status('listening', '等待语音输入')
                if debug:
                    self.get_logger().info(
                        "Mic started: mode=%s command=%s" % (
                            self._audio_mode, ' '.join(capture_command[:2])))
            except Exception as e:
                detail = str(e)
                self.get_logger().error(f"audio capture failed: {detail}")
                self._publish_asr_status(
                    'error', 'Newmine 麦克风打开失败', 'capture_error')
                time.sleep(2)
                continue

            # VAD 状态
            speech_buffer = bytearray()  # 说话期间的音频
            speech_frames = 0            # 高能量说话帧数
            speech_total_frames = 0      # 触发后的全部帧数
            silence_frames = 0           # 连续静音帧数
            in_speech = False
            speech_during_tts = False
            speech_tts_reference = ''
            log_ctr = 0
            pre_roll = deque(maxlen=max(1, int(
                self.get_parameter('vad_pre_roll_sec').value * 1000 / FRAME_MS)))
            noise_samples = deque(maxlen=max(5, int(5000 / FRAME_MS)))
            warmup_frames = max(10, int(500 / FRAME_MS))
            stream_session = None
            speech_started_at = 0.0

            while rclpy.ok() and not self._stop.is_set():
                # TTS 互斥检查：TTS 开始了就立即停止录音
                if not self._should_record():
                    break

                # 读取一帧音频
                data = proc.stdout.read(FRAME_BYTES)
                if len(data) < FRAME_BYTES:
                    break

                # 计算 RMS
                samples = struct.unpack('<%dh' % FRAME_SAMPLES, data)
                rms = (sum(s * s for s in samples) / len(samples)) ** 0.5
                if warmup_frames > 0:
                    noise_samples.append(rms)
                    pre_roll.append(data)
                    warmup_frames -= 1
                    if debug and warmup_frames == 0:
                        self.get_logger().info(
                            "VAD: noise calibration complete")
                    continue
                if noise_samples:
                    ordered_noise = sorted(noise_samples)
                    noise_floor = ordered_noise[len(ordered_noise) // 2]
                else:
                    noise_floor = vad_threshold_min / vad_noise_multiplier
                if noise_floor > vad_threshold_max:
                    # TTS residual or a noisy room can exceed the normal range.
                    # Follow that floor instead of pinning the threshold below it.
                    vad_threshold = min(12000.0, noise_floor * 1.25)
                else:
                    vad_threshold = max(
                        vad_threshold_min,
                        min(vad_threshold_max,
                            noise_floor * vad_noise_multiplier))

                if self._is_speech_frame(data, rms, vad_threshold):
                    # 检测到语音
                    if not in_speech:
                        in_speech = True
                        speech_started_at = time.monotonic()
                        speech_during_tts = self._tts_active
                        speech_tts_reference = (
                            self._current_tts_text if self._tts_active else '')
                        speech_buffer.extend(b''.join(pre_roll))
                        speech_total_frames = len(pre_roll)
                        stream_session = self._start_streaming_asr()
                        for pre_roll_frame in pre_roll:
                            stream_session = self._send_stream_frame(
                                stream_session, pre_roll_frame)
                        pre_roll.clear()
                        self._publish_asr_status(
                            'speech_detected', '检测到说话')
                        if debug:
                            self.get_logger().info(
                                "VAD: speech start (rms=%.0f threshold=%.0f noise=%.0f)" %
                                (rms, vad_threshold, noise_floor))
                    speech_buffer.extend(data)
                    stream_session = self._send_stream_frame(
                        stream_session, data)
                    speech_frames += 1
                    speech_total_frames += 1
                    silence_frames = 0
                else:
                    if in_speech:
                        speech_buffer.extend(data)  # 静音部分也保留，给ASR上下文
                        stream_session = self._send_stream_frame(
                            stream_session, data)
                        speech_total_frames += 1
                        silence_frames += 1
                        # 静音超过阈值 → 说话结束
                        if silence_frames * FRAME_MS / 1000 >= vad_silence_sec:
                            in_speech = False
                            if debug:
                                self.get_logger().info(
                                    "VAD: speech end (%.1fs, %d frames)" % (
                                        speech_total_frames * FRAME_MS / 1000,
                                        speech_frames))
                            # 检查最短时长 + 冷却时间
                            if speech_frames >= vad_min_frames and not self._asr_busy:
                                if time.monotonic() - self._last_asr_end < self._asr_cooldown:
                                    speech_buffer.clear()
                                    speech_frames = 0
                                    silence_frames = 0
                                else:
                                    pcm = bytes(speech_buffer)
                                    self._asr_busy = True
                                    self._publish_asr_status(
                                        'recognizing', '正在识别')
                                    if stream_session is not None:
                                        threading.Thread(
                                            target=self._finish_streaming_asr,
                                            args=(stream_session, pcm,
                                                  speech_during_tts,
                                                  speech_tts_reference,
                                                  speech_started_at),
                                            daemon=True).start()
                                    else:
                                        threading.Thread(
                                            target=self._do_asr,
                                            args=(pcm, speech_during_tts,
                                                  speech_tts_reference,
                                                  speech_started_at),
                                            daemon=True).start()
                                    speech_buffer.clear()
                                    speech_frames = 0
                                    speech_total_frames = 0
                                    silence_frames = 0
                                    speech_during_tts = False
                                    speech_tts_reference = ''
                                    stream_session = None
                            else:
                                self._publish_asr_status(
                                    'listening', '等待语音输入')
                            speech_buffer.clear()
                            speech_frames = 0
                            speech_total_frames = 0
                            silence_frames = 0
                    else:
                        noise_samples.append(rms)
                        pre_roll.append(data)

                # 超长说话保护
                if in_speech and speech_total_frames >= vad_max_frames:
                    if debug:
                        self.get_logger().info("VAD: max speech timeout, forcing send")
                    if not self._asr_busy:
                        pcm = bytes(speech_buffer)
                        self._asr_busy = True
                        self._publish_asr_status('recognizing', '正在识别')
                        if stream_session is not None:
                            threading.Thread(
                                target=self._finish_streaming_asr,
                                args=(stream_session, pcm, speech_during_tts,
                                      speech_tts_reference, speech_started_at),
                                daemon=True).start()
                        else:
                            threading.Thread(
                                target=self._do_asr,
                                args=(pcm, speech_during_tts,
                                      speech_tts_reference, speech_started_at),
                                daemon=True).start()
                    speech_buffer.clear()
                    speech_frames = 0
                    speech_total_frames = 0
                    silence_frames = 0
                    in_speech = False
                    speech_during_tts = False
                    speech_tts_reference = ''
                    stream_session = None

                # 调试日志
                log_ctr += 1
                if debug and log_ctr % 25 == 0:
                    self.get_logger().info(
                        "VAD: rms=%.0f threshold=%.0f speech=%s, frames=%d, asr_busy=%s" % (
                            rms, vad_threshold, in_speech, speech_frames,
                            self._asr_busy))

            # 停止 arecord
            if stream_session is not None:
                stream_session.close()
            if proc.poll() is None:
                proc.terminate()
            try:
                proc.wait(timeout=2)
            except Exception:
                proc.kill()
            self._recording = False

            # 如果正在说话时被 TTS 打断，丢弃未完成的语音
            if speech_buffer and not self._should_record():
                speech_buffer.clear()
                speech_frames = 0
                speech_total_frames = 0
                in_speech = False
                if debug:
                    self.get_logger().info("VAD: speech interrupted by TTS, discarded")

            if not self._stop.is_set():
                time.sleep(0.1)

    # ==================== ASR 识别 ====================
    def _publish_final_asr(self, text, during_tts, tts_reference,
                           started_at, transport):
        elapsed_ms = int(max(0.0, time.monotonic() - started_at) * 1000)
        msg = String()
        msg.data = json.dumps({
            'utteranceId': 'utt_' + uuid.uuid4().hex,
            'text': text,
            'aecReady': self._audio_mode == 'aec',
            'nearEnd': self._audio_mode == 'aec',
            'audioMode': self._audio_mode,
            'duringTts': bool(during_tts),
            'ttsReference': str(tts_reference or ''),
            'transport': transport,
            'asrLatencyMs': elapsed_ms,
            'endedAt': int(time.time() * 1000),
        }, ensure_ascii=False)
        self._asr_pub.publish(msg)
        self._publish_asr_status(
            'listening', '识别完成', latencyMs=elapsed_ms,
            transport=transport)

    def _finish_streaming_asr(self, session, pcm, during_tts=False,
                              tts_reference='', started_at=0.0):
        try:
            text = session.finish(timeout=max(0.8, min(3.0, float(
                self.get_parameter('asr_streaming_final_timeout').value))))
            if text:
                self._streaming_failures = 0
                self.get_logger().info(
                    'ASR streaming final: chars=%d latency=%dms' % (
                        len(text), int((time.monotonic() - started_at) * 1000)))
                self._publish_final_asr(
                    text, during_tts, tts_reference, started_at, 'streaming')
                self._last_asr_end = time.monotonic()
                return
            raise RuntimeError('streaming ASR returned no final text')
        except Exception as exc:
            self._note_streaming_failure(exc)
            if self.get_parameter('asr_streaming_fallback').value:
                self.get_logger().warning(
                    'streaming ASR failed; retrying duration endpoint: %s' %
                    str(exc)[:160])
                self._do_asr(
                    pcm, during_tts, tts_reference, started_at,
                    transport='duration_fallback', clear_busy=False)
                return
            self._publish_asr_status(
                'error', '语音识别失败，请稍后重试', 'asr_stream_error')
        finally:
            self._asr_busy = False

    def _do_asr(self, pcm, during_tts=False, tts_reference='', started_at=0.0,
                transport='duration', clear_busy=True):
        key = self.get_parameter('asr_api_key').value
        if not key:
            self.get_logger().error("ASR: No API key!")
            self._publish_asr_status(
                'error', '语音识别服务未配置', 'unauthorized')
            self._asr_busy = False
            return
        try:
            timeout = min(
                float(self.get_parameter('asr_timeout').value),
                max(3.0, float(self.get_parameter('asr_duration_timeout').value)))
            asr = WebSocketASR(key, timeout=timeout)
            text = asr.recognize(pcm)
            if text:
                self.get_logger().info(
                    'ASR duration final: chars=%d latency=%dms' % (
                        len(text), int((time.monotonic() - started_at) * 1000)))
                self._publish_final_asr(
                    text, during_tts, tts_reference, started_at, transport)
                # 短冷却只用于防重复，不阻断唤醒后的下一句命令。
                self._last_asr_end = time.monotonic()
                self._asr_cooldown = 0.4
            else:
                self.get_logger().info("ASR: (no speech detected)")
                self._publish_asr_status(
                    'no_speech', '等待语音输入')
        except Exception as e:
            self._asr_cooldown = 0.4
            self.get_logger().error(f"ASR FAIL: {e}")
            self._publish_asr_status(
                'error', '语音识别失败，请稍后重试', 'asr_error')
        finally:
            if clear_busy:
                self._asr_busy = False

    def destroy_node(self):
        self._stop.set()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = MicASRNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
