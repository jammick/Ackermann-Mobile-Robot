#!/usr/bin/env python3
"""Queued, streaming Doubao TTS player for Ackermann."""

import asyncio
import json
import os
import queue
import re
import shutil
import subprocess
import sys
import threading
import time
import uuid
import wave

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Empty, String
from std_srvs.srv import SetBool


_WS_PROTOCOL_DIR = "/home/sunrise/ros_car/src/voice/TTS Websocket Bidirection protocols"
if _WS_PROTOCOL_DIR not in sys.path:
    sys.path.insert(0, _WS_PROTOCOL_DIR)

TTS_SPEECH_RATE_MIN = -50
TTS_SPEECH_RATE_MAX = 100
TTS_LOUDNESS_RATE_MIN = -50
TTS_LOUDNESS_RATE_MAX = 100
PCM_RATE = 24000
PCM_FORMAT = "S16_LE"
PCM_CHANNELS = 1
MAX_SEGMENT_CHARS = 70
TARGET_SEGMENT_CHARS = 55


class TTSPlayerNode(Node):

    def __init__(self):
        super().__init__("tts_player")

        self.declare_parameter("tts_api_key", "")
        self.declare_parameter("tts_speaker", "zh_female_vv_uranus_bigtts")
        self.declare_parameter("tts_resource_id", "seed-tts-2.0")
        self.declare_parameter("tts_format", "pcm")
        self.declare_parameter("tts_speed", 0)
        self.declare_parameter("tts_volume", 0)
        self.declare_parameter("espeak_speed", 160)
        self.declare_parameter("espeak_volume", 100)
        self.declare_parameter(
            "audio_device", "plughw:CARD=duplexaudio,DEV=0")

        self._api_key = self.get_parameter("tts_api_key").value
        self._speaker = self.get_parameter("tts_speaker").value
        self._resource_id = self.get_parameter("tts_resource_id").value
        self._tts_format = "pcm"
        requested_format = str(self.get_parameter("tts_format").value).lower()
        if requested_format != "pcm":
            self.get_logger().warn(
                f"tts_format={requested_format} is overridden to pcm for streaming playback")
        self._tts_speed = self._clamp(
            self.get_parameter("tts_speed").value,
            TTS_SPEECH_RATE_MIN,
            TTS_SPEECH_RATE_MAX,
        )
        self._tts_volume = self._clamp(
            self.get_parameter("tts_volume").value,
            TTS_LOUDNESS_RATE_MIN,
            TTS_LOUDNESS_RATE_MAX,
        )
        self._espeak_speed = self.get_parameter("espeak_speed").value
        self._espeak_volume = self.get_parameter("espeak_volume").value
        self._audio_device = self.get_parameter("audio_device").value

        self._has_espeak = os.path.exists("/usr/bin/espeak-ng") or os.path.exists("/usr/bin/espeak")
        self._has_pulse = bool(shutil.which("pacat") and shutil.which("pactl"))
        self._online_ok = bool(self._api_key)
        self._ws_ok = False
        try:
            import websockets  # noqa: F401
            from protocols_ import EventType, MsgType  # noqa: F401
            self._ws_ok = True
        except ImportError as exc:
            self.get_logger().warn(f"WebSocket deps not available: {exc}")

        self._queue = queue.Queue(maxsize=32)
        self._shutdown = threading.Event()
        self._cancel_current = threading.Event()
        self._player_lock = threading.Lock()
        self._current_player = None
        self._current_text = ""
        self._current_route = "none"
        self._job_started = False
        self._music_focus_held = False
        self._last_audio_recovery_at = 0.0

        self.create_subscription(String, "/tts_text", self._on_text, 10)
        self.create_subscription(Empty, "/tts_stop", self._on_stop, 10)
        self.create_subscription(
            String, "/tts_interrupt", self._on_interrupt, 10)
        self.create_subscription(String, "/voice_select", self._voice_cb, 10)
        self.create_subscription(String, "/tts_config", self._on_tts_config, 10)
        cached_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            String, "/tts/config_cached", self._on_tts_config, cached_qos)
        self._tts_started_pub = self.create_publisher(String, "/tts_started", 10)
        self._tts_done_pub = self.create_publisher(String, "/tts_done", 10)
        self._playback_state_pub = self.create_publisher(
            String, "/tts/playback_state", 10)
        self._music_focus_client = self.create_client(SetBool, "/music/audio_focus")
        self._audio_focus_pub = self.create_publisher(String, "/audio/focus", 10)

        self._voice_names = {
            "vivi": "zh_female_vv_uranus_bigtts",
            "大壹": "zh_male_dayi_saturn_bigtts",
            "儒雅逸辰": "zh_male_ruyayichen_saturn_bigtts",
            "咪仔": "zh_female_mizai_saturn_bigtts",
            "鸡汤女": "zh_female_jitangnv_saturn_bigtts",
            "魅力女友": "zh_female_meilinvyou_saturn_bigtts",
            "流畅女声": "zh_female_santongyongns_saturn_bigtts",
        }

        self._worker = threading.Thread(target=self._worker_loop, daemon=True)
        self._worker.start()

        mode = "espeak-ng"
        if self._online_ok and self._ws_ok:
            mode = f"doubao-pcm-stream({self._speaker}) + espeak-fallback"
        elif self._online_ok:
            mode = "doubao-api(missing websockets) + espeak-fallback"
        self.get_logger().info(
            f"TTS player ready: {mode}, format=pcm, rate={PCM_RATE}, "
            f"speed={self._tts_speed}, volume={self._tts_volume}")

    @staticmethod
    def _clamp(value, low, high):
        return max(low, min(high, int(value)))

    @staticmethod
    def split_text(text, max_chars=MAX_SEGMENT_CHARS):
        """Split long Chinese text at sentence/clause boundaries."""
        text = re.sub(r"[ \t]+", " ", text.strip())
        if not text:
            return []

        sentences = [part.strip() for part in re.split(
            r"(?<=[。！？；.!?;\n])", text) if part.strip()]
        result = []
        for sentence in sentences:
            if len(sentence) <= max_chars:
                result.append(sentence)
                continue

            clauses = [part for part in re.split(
                r"(?<=[，、,:：,])", sentence) if part]
            current = ""
            for clause in clauses:
                if current and len(current) + len(clause) > max_chars:
                    result.append(current.strip())
                    current = ""
                while len(clause) > max_chars:
                    cut = max_chars
                    whitespace = clause.rfind(" ", TARGET_SEGMENT_CHARS, max_chars + 1)
                    if whitespace > 0:
                        cut = whitespace + 1
                    if current:
                        result.append(current.strip())
                        current = ""
                    result.append(clause[:cut].strip())
                    clause = clause[cut:]
                current += clause
            if current.strip():
                result.append(current.strip())
        return result

    @staticmethod
    def _sanitize_tts_text(text):
        """最终保障层：清洗 TTS 文本，过滤混入的 JSON/代码内容。"""
        raw = str(text or "").strip()
        if not raw:
            return ""
        try:
            if raw.startswith('{') and raw.endswith('}'):
                data = json.loads(raw)
                if isinstance(data, dict):
                    desc = str(data.get("desc", "") or data.get("explainText", "") or data.get("text", "")).strip()
                    if desc and not re.match(r'^[\{\[\]"\']+$', desc):
                        return desc
        except (json.JSONDecodeError, ValueError):
            pass
        cleaned = re.sub(r'```[\s\S]*?```', '', raw)
        cleaned = re.sub(r'`[^`]+`', '', cleaned)
        cleaned = re.sub(r'\{[^{}]*?"(?:action|vx|wz|name|desc|command|voice|city|volume|type|explainText)"[^{}]*?\}', '', cleaned)
        cleaned = re.sub(r'"(?:action|vx|wz|name|desc|command|voice|city|volume|explainText)"\s*:\s*"[^"]*"', '', cleaned)
        cleaned = re.sub(r'"(?:action|vx|wz|name|desc|command|voice|city|volume|explainText)"\s*:\s*[^,}\s]+', '', cleaned)
        cleaned = re.sub(r'\b(?:function|return|var|let|const|if|else|for|while|class|import|export|def|print)\b', '', cleaned)
        cleaned = re.sub(r'https?://\S+', '', cleaned)
        cleaned = re.sub(r'\s{2,}', ' ', cleaned)
        cleaned = re.sub(r'[，。！？、]{2,}', lambda m: m.group(0)[0], cleaned)
        cleaned = cleaned.strip(' ，。！？、,.:：；;')
        return cleaned

    def _on_text(self, msg):
        text = self._sanitize_tts_text(msg.data)
        if not text:
            self.get_logger().warn(
                f"TTS text empty after sanitization, dropped. Original: {repr(msg.data[:120])}")
            return
        try:
            self._queue.put_nowait(text)
            self._publish_playback_state(
                "queued", text, route="none", active=False)
            self.get_logger().info(
                f"TTS queued: chars={len(text)}, pending={self._queue.qsize()}")
        except queue.Full:
            self.get_logger().error("TTS queue full; request rejected")
            self._publish_playback_state(
                "failed", text, route="none", active=False,
                message="TTS queue full")

    def _on_stop(self, _msg):
        self.get_logger().info("TTS stop requested")
        self._cancel_current.set()
        self._clear_pending_queue()
        self._terminate_player()

    def _clear_pending_queue(self):
        while True:
            try:
                queued_text = self._queue.get_nowait()
                self._queue.task_done()
                self._publish_playback_state(
                    "canceled", queued_text, route="none", active=False)
            except queue.Empty:
                break

    def _on_interrupt(self, msg):
        """Cancel all older speech and queue one high-priority reply."""
        text = self._sanitize_tts_text(msg.data)
        if not text:
            return
        self.get_logger().info(
            "TTS priority interrupt requested: %s" % text)
        self._cancel_current.set()
        self._clear_pending_queue()
        try:
            # The worker owns the current item; after it observes cancel,
            # this becomes the first and only pending item.
            self._queue.put_nowait(text)
            self._publish_playback_state(
                "queued", text, route="none", active=False)
        except queue.Full:
            self._publish_playback_state(
                "failed", text, route="none", active=False,
                message="TTS interrupt queue full")
        self._terminate_player()

    def _worker_loop(self):
        while not self._shutdown.is_set():
            try:
                text = self._queue.get(timeout=0.2)
            except queue.Empty:
                continue

            self._cancel_current.clear()
            self._current_text = text
            self._current_route = "none"
            self._job_started = False
            try:
                self._set_music_focus(True)
                self._speak_job(text)
            except Exception as exc:
                self.get_logger().error(f"TTS job error: {exc}")
            finally:
                self._terminate_player()
                final_state = (
                    "canceled" if self._cancel_current.is_set()
                    else ("done" if self._job_started else "failed"))
                self._publish_playback_state(
                    final_state, text, route=self._current_route,
                    active=False)
                done = String()
                done.data = text
                self._tts_done_pub.publish(done)
                self._current_text = ""
                self._current_route = "none"
                self._queue.task_done()
                if self._queue.empty():
                    self._set_music_focus(False)

    def _set_music_focus(self, acquire):
        if acquire and self._music_focus_held:
            return True
        if not acquire and not self._music_focus_held:
            return True
        message = String()
        message.data = json.dumps({
            "owner": "tts",
            "acquire": bool(acquire),
            "reason": "tts_playback" if acquire else "tts_queue_drained",
            "requestId": "tts_focus_%d" % int(time.time() * 1000),
        })
        self._audio_focus_pub.publish(message)
        self._music_focus_held = bool(acquire)
        if acquire:
            time.sleep(0.08)
        return True

    def _publish_started(self, text):
        if self._job_started:
            return
        self._job_started = True
        self._publish_playback_state(
            "playing", text, route=self._current_route, active=True)
        msg = String()
        msg.data = text
        self._tts_started_pub.publish(msg)

    def _publish_playback_state(
            self, state, text, route="none", active=False, message=""):
        msg = String()
        msg.data = json.dumps({
            "active": bool(active),
            "route": str(route or "none"),
            "state": str(state or "failed"),
            "text": str(text or ""),
            "message": str(message or ""),
            "at": int(time.time() * 1000),
        }, ensure_ascii=False)
        self._playback_state_pub.publish(msg)

    def _speak_job(self, text):
        segments = self.split_text(text)
        if not segments:
            return
        self.get_logger().info(
            f"TTS start: chars={len(text)}, segments={len(segments)}")

        if self._online_ok and self._ws_ok:
            self._stream_segments(segments, text)
        else:
            for segment in segments:
                if self._cancel_current.is_set():
                    break
                self._espeak(segment, text)

    def _stream_segments(self, segments, full_text):
        player = None
        for index, segment in enumerate(segments):
            if self._cancel_current.is_set():
                break
            if player is None:
                player = self._start_pcm_player()
                if player is None:
                    self.get_logger().warn("PCM player unavailable; using espeak")
                    self._espeak(segment, full_text)
                    continue

            received = 0

            def on_chunk(payload):
                nonlocal received
                if self._cancel_current.is_set():
                    raise RuntimeError("TTS canceled")
                if player.poll() is not None or player.stdin is None:
                    raise RuntimeError("PCM player exited")
                self._publish_started(full_text)
                player.stdin.write(payload)
                player.stdin.flush()
                received += len(payload)

            last_error = None
            for attempt in range(2):
                try:
                    self._run_ws_session(segment, on_chunk)
                    last_error = None
                    break
                except Exception as exc:
                    last_error = exc
                    if self._cancel_current.is_set() or received > 0 or attempt > 0:
                        break
                    self.get_logger().warn(
                        f"TTS segment {index + 1} failed before audio; retrying: {exc}")

            if received > 0:
                self.get_logger().info(
                    f"TTS segment {index + 1}/{len(segments)}: {received} PCM bytes")
                if last_error is not None:
                    self.get_logger().warn(
                        f"TTS segment ended after partial audio: {last_error}")
                continue

            if last_error is not None:
                self.get_logger().warn(
                    f"Online TTS segment failed; using espeak: {last_error}")
            self._finish_player(player)
            player = None
            if not self._cancel_current.is_set():
                self._espeak(segment, full_text)

        if player is not None:
            self._finish_player(player)

    def _run_ws_session(self, text, on_chunk):
        loop = asyncio.new_event_loop()
        try:
            loop.run_until_complete(self._ws_session(text, on_chunk))
        finally:
            loop.close()

    async def _ws_session(self, text, on_chunk):
        import websockets
        from protocols_ import (
            EventType,
            MsgType,
            finish_connection,
            finish_session,
            receive_message,
            start_connection,
            start_session,
            task_request,
        )

        headers = {
            "X-Api-Key": self._api_key,
            "X-Api-Resource-Id": self._resource_id,
            "X-Api-Connect-Id": str(uuid.uuid4()),
        }
        async with websockets.connect(
            "wss://openspeech.bytedance.com/api/v3/tts/bidirection",
            additional_headers=headers,
            max_size=10 * 1024 * 1024,
        ) as ws:
            await start_connection(ws)
            msg = await receive_message(ws)
            if msg.event == EventType.ConnectionFailed:
                raise RuntimeError(msg.payload.decode("utf-8", errors="ignore"))

            session_id = str(uuid.uuid4())
            config_payload = json.dumps({
                "user": {"uid": "smart_car"},
                "event": 100,
                "req_params": {
                    "speaker": self._speaker,
                    "audio_params": {
                        "format": "pcm",
                        "sample_rate": PCM_RATE,
                        "speech_rate": self._tts_speed,
                        "loudness_rate": self._tts_volume,
                    },
                },
            }).encode("utf-8")
            await start_session(ws, config_payload, session_id)
            msg = await receive_message(ws)
            if msg.event == EventType.SessionFailed:
                raise RuntimeError(msg.payload.decode("utf-8", errors="ignore"))

            text_payload = json.dumps({
                "event": 200,
                "req_params": {"text": text},
            }).encode("utf-8")
            await task_request(ws, text_payload, session_id)
            await finish_session(ws, session_id)

            while not self._cancel_current.is_set():
                try:
                    msg = await asyncio.wait_for(receive_message(ws), timeout=15)
                except asyncio.TimeoutError as exc:
                    raise RuntimeError("timeout waiting for audio") from exc
                if msg.type == MsgType.Error:
                    detail = msg.payload.decode("utf-8", errors="ignore")
                    raise RuntimeError(f"code={msg.error_code}, {detail}")
                if msg.event == EventType.TTSResponse and msg.payload:
                    on_chunk(msg.payload)
                elif msg.event in (EventType.TTSEnded, EventType.SessionFinished):
                    break
                elif msg.event == EventType.SessionFailed:
                    raise RuntimeError(msg.payload.decode("utf-8", errors="ignore"))
            try:
                await finish_connection(ws)
            except Exception:
                pass

    def _pcm_commands(self):
        base = ["-q", "-t", "raw", "-f", PCM_FORMAT, "-r", str(PCM_RATE), "-c", str(PCM_CHANNELS)]
        commands = []
        pulse_sink = self._pulse_sink()
        if pulse_sink:
            commands.append(([
                "pacat", "--playback", "--device=" + pulse_sink,
                "--format=s16le", f"--rate={PCM_RATE}",
                # A slightly deeper buffer avoids audible gaps when Nav2 or
                # rosbridge briefly pre-empts this CPU.
                f"--channels={PCM_CHANNELS}", "--latency-msec=140",
            ], "aec" if pulse_sink == "r3plus_aec_sink" else "direct"))
        commands.append((
            ["aplay", "-D", self._audio_device] + base, "direct"))
        commands.extend([
            (["aplay", "-D", "pulse"] + base, "direct"),
            (["aplay", "-D", "default"] + base, "direct"),
        ])
        return commands

    def _pulse_sink(self):
        if not self._has_pulse or not shutil.which("pactl"):
            return ""
        try:
            listed = subprocess.run(
                ["pactl", "list", "short", "sinks"],
                capture_output=True, text=True, timeout=3)
            if listed.returncode != 0:
                return ""
            sinks = [
                fields[1] for fields in (
                    line.split("\t") for line in listed.stdout.splitlines())
                if len(fields) > 1
            ]
            default = subprocess.run(
                ["pactl", "get-default-sink"],
                capture_output=True, text=True, timeout=3)
            name = default.stdout.strip() if default.returncode == 0 else ""
            # TTS uses the physical/default sink. mic_asr already pauses capture
            # for a direct TTS route, while the virtual AEC sink is known to
            # stall on this board after USB route changes.
            if name in sinks and name != "r3plus_aec_sink":
                return name
            direct = next(
                (sink for sink in sinks if sink != "r3plus_aec_sink"), "")
            return direct or ("r3plus_aec_sink" if "r3plus_aec_sink" in sinks else "")
        except Exception:
            return ""

    def _start_pcm_player(self):
        self._recover_pulse_output()
        for command, route in self._pcm_commands():
            try:
                player = subprocess.Popen(
                    command,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.PIPE,
                    bufsize=0,
                )
                time.sleep(0.08)
                if player.poll() is None:
                    self._current_route = route
                    with self._player_lock:
                        self._current_player = player
                    return player
                detail = player.stderr.read().decode(
                    "utf-8", errors="replace").strip() if player.stderr else ""
                self.get_logger().warn(
                    "Audio output failed (%s): %s" % (
                        command[0], detail or "unknown error"))
            except Exception as exc:
                self.get_logger().warn(
                    "Audio output failed (%s): %s" % (
                        command[0] if command else "unknown", exc))
        return None

    def _recover_pulse_output(self):
        """Wake stale PulseAudio sinks before opening a new TTS stream.

        The Astra/Pulse stack can occasionally leave a sink muted after USB
        route changes. Do not suspend/resume the physical sink here: doing so
        before every sentence creates an audible click or clipped first chunk.
        """
        if not self._has_pulse or time.monotonic() - self._last_audio_recovery_at < 2.0:
            return
        self._last_audio_recovery_at = time.monotonic()
        try:
            default = subprocess.run(
                ["pactl", "get-default-sink"], capture_output=True,
                text=True, timeout=2)
            sinks = ["r3plus_aec_sink"]
            if default.returncode == 0 and default.stdout.strip():
                sinks.append(default.stdout.strip())
            for sink in dict.fromkeys(sinks):
                subprocess.run(
                    ["pactl", "set-sink-mute", sink, "0"],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    timeout=2)
        except Exception as exc:
            self.get_logger().warn(f"PulseAudio output recovery skipped: {exc}")

    def _finish_player(self, player):
        if player is None:
            return
        try:
            if player.stdin:
                player.stdin.close()
            player.wait(timeout=30)
        except Exception:
            try:
                player.kill()
            except Exception:
                pass
        finally:
            with self._player_lock:
                if self._current_player is player:
                    self._current_player = None

    def _terminate_player(self):
        with self._player_lock:
            player = self._current_player
            self._current_player = None
        if player is None:
            return
        try:
            if player.stdin:
                player.stdin.close()
        except Exception:
            pass
        try:
            player.terminate()
            player.wait(timeout=1)
        except Exception:
            try:
                player.kill()
            except Exception:
                pass

    def _espeak(self, text, full_text):
        if not self._has_espeak or self._cancel_current.is_set():
            return False
        self._current_route = (
            "aec" if self._pulse_sink() == "r3plus_aec_sink"
            else "direct")
        self._publish_started(full_text)
        executable = "espeak-ng" if os.path.exists("/usr/bin/espeak-ng") else "espeak"
        wav_path = f"/tmp/_tts_espeak_{os.getpid()}.wav"
        command = [
            executable,
            "-v", "zh",
            "-s", str(self._espeak_speed),
            "-a", str(self._espeak_volume),
            "-w", wav_path,
            text,
        ]
        try:
            result = subprocess.run(command, timeout=20, capture_output=True)
            if result.returncode != 0 or not os.path.exists(wav_path):
                return False
            return self._play_file(wav_path)
        except Exception as exc:
            self.get_logger().warn(f"espeak error: {exc}")
            return False
        finally:
            try:
                os.remove(wav_path)
            except OSError:
                pass

    def _play_file(self, filepath):
        pulse_sink = self._pulse_sink()
        duration = 0.0
        try:
            with wave.open(filepath, "rb") as wav_file:
                duration = wav_file.getnframes() / float(wav_file.getframerate())
        except Exception:
            pass
        playback_deadline = max(5.0, min(60.0, duration + 3.0))
        commands = [
            ["paplay", "--device=" + pulse_sink, filepath] if pulse_sink else None,
            ["aplay", "-D", self._audio_device, filepath, "-q"],
            ["aplay", "-D", "pulse", filepath, "-q"],
            ["aplay", "-D", "default", filepath, "-q"],
        ]
        for command in commands:
            if command is None or self._cancel_current.is_set():
                continue
            player = None
            try:
                player = subprocess.Popen(
                    command,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.PIPE,
                )
                with self._player_lock:
                    self._current_player = player
                started_at = time.monotonic()
                while player.poll() is None and not self._cancel_current.wait(0.1):
                    if time.monotonic() - started_at >= playback_deadline:
                        self.get_logger().warn(
                            "Audio file output timed out (%s)" % command[0])
                        player.terminate()
                        break
                if self._cancel_current.is_set() and player.poll() is None:
                    player.terminate()
                success = player.wait(timeout=2) == 0
                if not success:
                    detail = player.stderr.read().decode(
                        "utf-8", errors="replace").strip() if player.stderr else ""
                    self.get_logger().warn(
                        "Audio file output failed (%s): %s" % (
                            command[0], detail or "unknown error"))
                if success:
                    return True
                continue
            except Exception as exc:
                self.get_logger().warn(
                    "Audio file output failed (%s): %s" % (
                        command[0] if command else "unknown", exc))
                continue
            finally:
                with self._player_lock:
                    if player is not None and self._current_player is player:
                        self._current_player = None
        return False

    def _on_tts_config(self, msg):
        try:
            config = json.loads(msg.data)
            if "speaker" in config:
                name = str(config["speaker"])
                self._speaker = next(
                    (value for key, value in self._voice_names.items()
                     if key.lower() == name.lower()),
                    name,
                )
            if "speed" in config:
                value = int(config["speed"])
                value = value * (10 if value <= 0 else 20) if -5 <= value <= 5 else value
                self._tts_speed = self._clamp(value, TTS_SPEECH_RATE_MIN, TTS_SPEECH_RATE_MAX)
            if "volume" in config:
                value = int(config["volume"])
                value = value * (10 if value <= 0 else 20) if -5 <= value <= 5 else value
                self._tts_volume = self._clamp(value, TTS_LOUDNESS_RATE_MIN, TTS_LOUDNESS_RATE_MAX)
            if config.get("api_key"):
                self._api_key = config["api_key"]
                self._online_ok = True
            self.get_logger().info(
                f"TTS config updated: speaker={self._speaker}, "
                f"speed={self._tts_speed}, volume={self._tts_volume}, online={self._online_ok}")
        except Exception as exc:
            self.get_logger().warn(f"Invalid TTS config: {exc}")

    def _voice_cb(self, msg):
        name = msg.data.strip()
        if not name:
            return
        self._speaker = next(
            (value for key, value in self._voice_names.items()
             if key.lower() == name.lower()),
            name,
        )
        self.get_logger().info(f"Voice switched to: {self._speaker}")

    def destroy_node(self):
        self._shutdown.set()
        self._cancel_current.set()
        self._terminate_player()
        if self._worker.is_alive():
            self._worker.join(timeout=2)
        self._set_music_focus(False)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TTSPlayerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
