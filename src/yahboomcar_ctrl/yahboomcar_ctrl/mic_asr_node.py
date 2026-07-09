#!/usr/bin/env python3
"""
mic_asr_node.py - 麦克风 ASR 节点 (VAD + 云端ASR + TTS互斥)

核心设计:
  - 麦克风和扬声器互斥: TTS播放时停止录音，播放结束后恢复
  - 能量VAD: 检测说话开始/结束，整句发送云端ASR
  - 一句话 = 一次ASR = 一次LLM，不会重复触发
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

import subprocess
import struct
import time
import threading
import json
import uuid
import gzip
import ssl

try:
    import websocket
    HAS_WS = True
except ImportError:
    HAS_WS = False

# ==================== 火山引擎 ASR 协议 ====================
def _build_frame(msg_type, flags, serial, compress, payload):
    hdr = bytes([0x11, ((msg_type << 4) | flags), ((serial << 4) | compress), 0x00])
    return hdr + struct.pack('>I', len(payload)) + payload

def _build_full_request():
    payload = json.dumps({
        "user": {"uid": "r3plus"},
        "audio": {"format": "pcm", "rate": 16000, "bits": 16, "channel": 1, "language": "zh-CN"},
        "request": {"model_name": "bigmodel", "enable_itn": True, "enable_punc": True,
                     "enable_ddc": False, "result_type": "full"}
    }).encode()
    return _build_frame(1, 0, 1, 1, gzip.compress(payload))

def _build_audio_frame(pcm_chunk, is_last=False):
    flags = 2 if is_last else 0
    return _build_frame(2, flags, 0, 1, gzip.compress(pcm_chunk))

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

ASR_URL = "wss://openspeech.bytedance.com/api/v3/sauc/bigmodel_nostream"
ASR_RES = "volc.seedasr.sauc.duration"
FRAME_MS = 200
FRAME_SAMPLES = 3200
FRAME_BYTES = 6400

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
                        result = r.get("result", {})
                        chunk_text = result.get("text", "").strip()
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

# ==================== ROS2 节点 ====================
class MicASRNode(Node):
    """VAD + 云端 ASR + TTS 互斥

    麦克风和扬声器互斥: TTS播放时停止录音，播放结束后恢复。
    能量VAD检测说话开始/结束，整句发送云端ASR。
    """

    def __init__(self):
        super().__init__('mic_asr')

        self.declare_parameter('mic_device', 'plughw:CARD=Newmine,DEV=0')
        self.declare_parameter('asr_api_key', '')
        self.declare_parameter('asr_timeout', 20.0)
        self.declare_parameter('debug_vad', True)

        # VAD 参数
        self.declare_parameter('vad_threshold', 800)      # RMS 阈值（说话 > 此值）
        self.declare_parameter('vad_silence_sec', 1.5)     # 静音多久认为说话结束
        self.declare_parameter('vad_min_speech_sec', 0.5)  # 最短说话时长（太短忽略）
        self.declare_parameter('vad_max_speech_sec', 15.0) # 最长说话时长（超时强制发送）

        self._asr_pub = self.create_publisher(String, '/asr_text', 10)

        # TTS 互斥
        self._tts_active = False
        self._tts_done_time = 0.0
        self._tts_resume_delay = 1.5  # TTS 结束后等1.5秒再恢复录音
        self.create_subscription(String, '/tts_text', self._on_tts_start, 10)
        self.create_subscription(String, '/tts_done', self._on_tts_end, 10)

        # 录音控制
        self._stop = threading.Event()
        self._recording = False       # arecord 是否在运行
        self._record_lock = threading.Lock()
        self._asr_busy = False
        self._asr_cooldown = 1.0      # ASR 冷却时间，识别成功后自动延长
        self._last_asr_end = 0.0

        # 启动主循环
        self._thread = threading.Thread(target=self._main_loop, daemon=True)
        self._thread.start()

        self.get_logger().info(
            f"MicASR ready: device={self.get_parameter('mic_device').value}, "
            f"VAD + cloud ASR + TTS mutual exclusion"
        )

    # ==================== TTS 互斥 ====================
    def _on_tts_start(self, msg):
        """TTS 开始 → 停止录音"""
        self._tts_active = True
        self.get_logger().info("TTS started — stopping mic")

    def _on_tts_end(self, msg):
        """TTS 结束 → 延迟后恢复录音"""
        self._tts_active = False
        self._tts_done_time = time.monotonic()
        self.get_logger().info("TTS done — mic resumes in %.1fs" % self._tts_resume_delay)

    def _should_record(self):
        """是否应该录音（TTS互斥检查）"""
        if self._tts_active:
            return False
        if self._tts_done_time > 0 and time.monotonic() - self._tts_done_time < self._tts_resume_delay:
            return False
        return True

    # ==================== 主循环 ====================
    def _main_loop(self):
        device = self.get_parameter('mic_device').value
        vad_threshold = self.get_parameter('vad_threshold').value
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

            # 启动 arecord
            try:
                proc = subprocess.Popen(
                    ['arecord', '-D', device, '-f', 'S16_LE', '-r', '16000', '-c', '1'],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                    bufsize=FRAME_BYTES * 2)
                self._recording = True
                if debug:
                    self.get_logger().info("Mic started: %s" % device)
            except Exception as e:
                self.get_logger().error(f"arecord failed: {e}")
                time.sleep(2)
                continue

            # VAD 状态
            speech_buffer = bytearray()  # 说话期间的音频
            speech_frames = 0            # 说话帧数
            silence_frames = 0           # 连续静音帧数
            in_speech = False
            log_ctr = 0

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

                if rms > vad_threshold:
                    # 检测到语音
                    if not in_speech:
                        in_speech = True
                        if debug:
                            self.get_logger().info("VAD: speech start (rms=%.0f)" % rms)
                    speech_buffer.extend(data)
                    speech_frames += 1
                    silence_frames = 0
                else:
                    if in_speech:
                        speech_buffer.extend(data)  # 静音部分也保留，给ASR上下文
                        silence_frames += 1
                        # 静音超过阈值 → 说话结束
                        if silence_frames * FRAME_MS / 1000 >= vad_silence_sec:
                            in_speech = False
                            if debug:
                                self.get_logger().info(
                                    "VAD: speech end (%.1fs, %d frames)" % (
                                        speech_frames * FRAME_MS / 1000, speech_frames))
                            # 检查最短时长 + 冷却时间
                            if speech_frames >= vad_min_frames and not self._asr_busy:
                                if time.monotonic() - self._last_asr_end < self._asr_cooldown:
                                    speech_buffer.clear()
                                    speech_frames = 0
                                    silence_frames = 0
                                else:
                                    pcm = bytes(speech_buffer)
                                    self._asr_busy = True
                                    threading.Thread(target=self._do_asr, args=(pcm,), daemon=True).start()
                                    speech_buffer.clear()
                                    speech_frames = 0
                                    silence_frames = 0
                    # 不在说话中，丢弃静音帧

                # 超长说话保护
                if in_speech and speech_frames >= vad_max_frames:
                    if debug:
                        self.get_logger().info("VAD: max speech timeout, forcing send")
                    if not self._asr_busy:
                        pcm = bytes(speech_buffer)
                        self._asr_busy = True
                        threading.Thread(target=self._do_asr, args=(pcm,), daemon=True).start()
                    speech_buffer.clear()
                    speech_frames = 0
                    silence_frames = 0
                    in_speech = False

                # 调试日志
                log_ctr += 1
                if debug and log_ctr % 25 == 0:
                    self.get_logger().info(
                        "VAD: rms=%.0f, speech=%s, frames=%d, asr_busy=%s" % (
                            rms, in_speech, speech_frames, self._asr_busy))

            # 停止 arecord
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except:
                proc.kill()
            self._recording = False

            # 如果正在说话时被 TTS 打断，丢弃未完成的语音
            if speech_buffer and not self._should_record():
                speech_buffer.clear()
                speech_frames = 0
                in_speech = False
                if debug:
                    self.get_logger().info("VAD: speech interrupted by TTS, discarded")

            if not self._stop.is_set():
                time.sleep(0.1)

    # ==================== ASR 识别 ====================
    def _do_asr(self, pcm):
        key = self.get_parameter('asr_api_key').value
        if not key:
            self.get_logger().error("ASR: No API key!")
            self._asr_busy = False
            return
        try:
            asr = WebSocketASR(key, timeout=self.get_parameter('asr_timeout').value)
            text = asr.recognize(pcm)
            if text:
                self.get_logger().info(f'ASR OK: "{text}"')
                msg = String()
                msg.data = text
                self._asr_pub.publish(msg)
                # 识别成功后冷却3秒，防止同一句话被多个chunk重复识别
                self._last_asr_end = time.monotonic()
                self._asr_cooldown = 3.0
            else:
                self.get_logger().info("ASR: (no speech detected)")
        except Exception as e:
            self._asr_cooldown = 1.0
            self.get_logger().error(f"ASR FAIL: {e}")
        finally:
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
