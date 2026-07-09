"""
tts_player_node.py - 豆包 TTS 语音播报节点

订阅 /tts_text (std_msgs/String)
使用豆包语音合成大模型 V3 双向流式 WebSocket 接口
离线回退: espeak-ng

PulseAudio 占据了 ES8326 的 alsa-sink, 直接 aplay 会 Device busy。
解决方案: 优先用 paplay (PulseAudio), 回退用 aplay + pulse 设备。

修复记录:
  - speed/volume 参数范围修正为豆包 TTS API 要求的 [-50, 100]
  - 添加参数范围裁剪，防止越界
  - 增加调试日志，便于排查配置推送问题
"""

import asyncio
import json
import os
import subprocess
import sys
import threading
import uuid

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# 添加豆包 TTS 官方协议库路径
_WS_PROTOCOL_DIR = "/home/sunrise/ros_car/src/voice/TTS Websocket Bidirection protocols"
if _WS_PROTOCOL_DIR not in sys.path:
    sys.path.insert(0, _WS_PROTOCOL_DIR)

# 豆包 TTS API 参数范围
TTS_SPEECH_RATE_MIN = -50
TTS_SPEECH_RATE_MAX = 100
TTS_LOUDNESS_RATE_MIN = -50
TTS_LOUDNESS_RATE_MAX = 100


class TTSPlayerNode(Node):

    def __init__(self):
        super().__init__("tts_player")

        self.declare_parameter("tts_api_key", "")
        self.declare_parameter("tts_speaker", "zh_female_vv_uranus_bigtts")
        self.declare_parameter("tts_resource_id", "seed-tts-2.0")
        self.declare_parameter("tts_format", "wav")
        self.declare_parameter("tts_speed", 0)
        self.declare_parameter("tts_volume", 0)
        self.declare_parameter("espeak_speed", 160)
        self.declare_parameter("espeak_volume", 100)
        self.declare_parameter("audio_device", "plughw:2,0")

        self._api_key = self.get_parameter("tts_api_key").value
        self._speaker = self.get_parameter("tts_speaker").value
        self._resource_id = self.get_parameter("tts_resource_id").value
        self._tts_format = self.get_parameter("tts_format").value
        self._tts_speed = max(TTS_SPEECH_RATE_MIN, min(TTS_SPEECH_RATE_MAX, self.get_parameter("tts_speed").value))
        self._tts_volume = max(TTS_LOUDNESS_RATE_MIN, min(TTS_LOUDNESS_RATE_MAX, self.get_parameter("tts_volume").value))
        self._espeak_speed = self.get_parameter("espeak_speed").value
        self._espeak_volume = self.get_parameter("espeak_volume").value
        self._audio_device = self.get_parameter("audio_device").value

        self._busy = False
        self._has_espeak = os.path.exists("/usr/bin/espeak-ng") or os.path.exists("/usr/bin/espeak")
        self._has_pulse = os.path.exists("/usr/bin/paplay")
        self._online_ok = bool(self._api_key)

        # 尝试导入 websockets 和协议库
        self._ws_ok = False
        try:
            import websockets  # noqa: F401
            from protocols_ import MsgType, EventType  # noqa: F401
            self._ws_ok = True
        except ImportError as e:
            self.get_logger().warn(f"WebSocket deps not available: {e}")

        self.create_subscription(String, "/tts_text", self._cb, 10)
        self._tts_done_pub = self.create_publisher(String, "/tts_done", 10)
        self.create_subscription(String, "/voice_select", self._voice_cb, 10)

        # 订阅 /tts_config 话题，支持小程序运行时修改 TTS 配置
        self._tts_config_sub = self.create_subscription(
            String, "/tts_config", self._on_tts_config, 10)

        # 可选音色列表 (TTS 2.0)
        self._voice_names = {
            "vivi": "zh_female_vv_uranus_bigtts",
            "大壹": "zh_male_dayi_saturn_bigtts",
            "儒雅逸辰": "zh_male_ruyayichen_saturn_bigtts",
            "咪仔": "zh_female_mizai_saturn_bigtts",
            "鸡汤女": "zh_female_jitangnv_saturn_bigtts",
            "魅力女友": "zh_female_meilinvyou_saturn_bigtts",
            "流畅女声": "zh_female_santongyongns_saturn_bigtts",
        }

        mode = "espeak-ng"
        if self._online_ok and self._ws_ok:
            mode = f"doubao-ws({self._speaker}) + espeak-fallback"
        elif self._online_ok:
            mode = "doubao-api(missing websockets) + espeak-fallback"
        elif self._has_espeak:
            mode = "espeak-ng"
        self.get_logger().info(f"TTS player ready: {mode}, speed={self._tts_speed}, volume={self._tts_volume}")

    def _cb(self, msg):
        text = msg.data.strip()
        if not text or self._busy:
            return
        t = threading.Thread(target=self._speak, args=(text,), daemon=True)
        t.start()

    def _on_tts_config(self, msg):
        """运行时接收 TTS 配置 (JSON 格式)

        支持字段:
          speaker: string (音色ID或中文别名)
          speed: int (-50 ~ +100, 豆包TTS API speech_rate 范围)
          volume: int (-50 ~ +100, 豆包TTS API loudness_rate 范围)
          api_key: string (TTS API密钥)
        """
        try:
            config = json.loads(msg.data)
            self.get_logger().info(f"TTS config received: {config}")

            if "speaker" in config:
                name = config["speaker"]
                # Case-insensitive lookup for voice name aliases
                speaker_id = None
                for k, v in self._voice_names.items():
                    if k.lower() == str(name).lower():
                        speaker_id = v
                        break
                self._speaker = speaker_id if speaker_id else name
            if "speed" in config:
                raw_speed = int(config["speed"])
                # 旧版小程序可能发送 [-5, 5] 范围的值，映射到 [-50, 100]
                if -5 <= raw_speed <= 5:
                    if raw_speed <= 0:
                        self._tts_speed = raw_speed * 10  # -5→-50, 0→0
                    else:
                        self._tts_speed = raw_speed * 20  # 5→100
                else:
                    self._tts_speed = raw_speed
                # 裁剪到 API 允许范围
                self._tts_speed = max(TTS_SPEECH_RATE_MIN, min(TTS_SPEECH_RATE_MAX, self._tts_speed))
            if "volume" in config:
                raw_volume = int(config["volume"])
                # 同上，兼容旧版范围
                if -5 <= raw_volume <= 5:
                    if raw_volume <= 0:
                        self._tts_volume = raw_volume * 10
                    else:
                        self._tts_volume = raw_volume * 20
                else:
                    self._tts_volume = raw_volume
                self._tts_volume = max(TTS_LOUDNESS_RATE_MIN, min(TTS_LOUDNESS_RATE_MAX, self._tts_volume))
            if "api_key" in config and config["api_key"]:
                self._api_key = config["api_key"]
                self._online_ok = bool(self._api_key)

            self.get_logger().info(
                f"TTS config updated: speaker={self._speaker}, "
                f"speed={self._tts_speed}, volume={self._tts_volume}, "
                f"online={self._online_ok}")
        except Exception as e:
            self.get_logger().warn(f"Invalid TTS config: {e}")

    def _voice_cb(self, msg):
        """切换音色"""
        name = msg.data.strip()
        # Case-insensitive lookup for voice name aliases
        speaker_id = None
        for k, v in self._voice_names.items():
            if k.lower() == name.lower():
                speaker_id = v
                break
        speaker = speaker_id if speaker_id else name
        self._speaker = speaker
        self.get_logger().info(f"Voice switched to: {speaker}")

    def _speak(self, text):
        self._busy = True
        try:
            # 优先豆包 TTS WebSocket
            if self._online_ok and self._ws_ok:
                ok = self._ws_tts(text)
                if ok:
                    return
                self.get_logger().warn("Online TTS failed, fallback to espeak")
            # 离线回退
            if self._has_espeak:
                self._espeak(text)
            else:
                self.get_logger().warn("No TTS engine available")
        except Exception as e:
            self.get_logger().warn(f"TTS error: {e}")
        finally:
            self._busy = False
            done_msg = String(); done_msg.data = text
            self._tts_done_pub.publish(done_msg)

    def _ws_tts(self, text):
        """豆包 TTS V3 双向流式 WebSocket"""
        try:
            loop = asyncio.new_event_loop()
            chunks = loop.run_until_complete(self._ws_session(text))
            loop.close()
        except Exception as e:
            self.get_logger().warn(f"TTS WS error: {e}")
            return False

        if not chunks:
            self.get_logger().warn("TTS WS: no audio data")
            return False

        audio_data = b"".join(chunks)
        ext = self._tts_format
        out_path = f"/tmp/_tts_online.{ext}"
        with open(out_path, "wb") as f:
            f.write(audio_data)

        self.get_logger().info(f"TTS WS: '{text}' -> {len(audio_data)} bytes (speed={self._tts_speed}, volume={self._tts_volume})")
        return self._play_audio(out_path)

    async def _ws_session(self, text):
        """单次 WebSocket TTS 会话，返回音频 chunks 列表

        V3 双向流式流程:
        1. start_connection → ConnectionStarted
        2. start_session (只传配置) → SessionStarted
        3. task_request (传文本) → TTSResponse... → TTSEnded
        4. finish_session → SessionFinished
        5. finish_connection
        """
        import websockets
        from protocols_ import (
            MsgType, MsgTypeFlagBits, EventType, Message,
            start_connection, start_session, finish_session,
            finish_connection, receive_message, task_request,
        )

        url = "wss://openspeech.bytedance.com/api/v3/tts/bidirection"
        headers = {
            "X-Api-Key": self._api_key,
            "X-Api-Resource-Id": self._resource_id,
            "X-Api-Connect-Id": str(uuid.uuid4()),
        }

        audio_chunks = []

        async with websockets.connect(
            url, additional_headers=headers, max_size=10 * 1024 * 1024
        ) as ws:
            # 1. 建立连接
            await start_connection(ws)
            msg = await receive_message(ws)
            if msg.event == EventType.ConnectionFailed:
                raise RuntimeError(f"WS connection failed: {msg.payload.decode('utf-8', errors='ignore')}")
            self.get_logger().info("WS connected")

            # 2. 启动会话 (只传配置，不传文本)
            session_id = str(uuid.uuid4())
            config_payload = json.dumps({
                "user": {"uid": "smart_car"},
                "event": 100,
                "req_params": {
                    "speaker": self._speaker,
                    "audio_params": {
                        "format": self._tts_format,
                        "sample_rate": 24000,
                        # 豆包 TTS API: speech_rate 范围 [-50, 100], loudness_rate 范围 [-50, 100]
                        "speech_rate": self._tts_speed,
                        "loudness_rate": self._tts_volume,
                    },
                },
            }).encode("utf-8")
            await start_session(ws, config_payload, session_id)

            # 等待 SessionStarted
            msg = await receive_message(ws)
            if msg.event == EventType.SessionFailed:
                err = msg.payload.decode("utf-8", errors="ignore")
                raise RuntimeError(f"Session failed: {err}")
            self.get_logger().info(f"Session started: {msg.event}")

            # 3. 发送文本任务
            text_payload = json.dumps({
                "event": 200,
                "req_params": {
                    "text": text,
                },
            }).encode("utf-8")
            await task_request(ws, text_payload, session_id)

            # 4. 没有更多文本时立即发送 finish_session (触发 TTSEnded)
            await finish_session(ws, session_id)

            # 5. 接收音频数据 (TTSResponse + TTSEnded + SessionFinished)
            while True:
                try:
                    msg = await asyncio.wait_for(receive_message(ws), timeout=15)
                except asyncio.TimeoutError:
                    self.get_logger().warn("TTS WS: timeout waiting for audio")
                    break

                if msg.type == MsgType.Error:
                    err_text = msg.payload.decode("utf-8", errors="ignore")
                    raise RuntimeError(f"WS error: code={msg.error_code}, {err_text}")

                # 收集音频数据 (AudioOnlyServer 也携带音频)
                if msg.event == EventType.TTSResponse:
                    if msg.payload:
                        audio_chunks.append(msg.payload)
                elif msg.event in (EventType.TTSEnded, EventType.SessionFinished):
                    break
                elif msg.event == EventType.SessionFailed:
                    err = msg.payload.decode("utf-8", errors="ignore")
                    raise RuntimeError(f"Session failed: {err}")

            # 6. 结束连接
            await finish_connection(ws)

        return audio_chunks

    def _play_audio(self, filepath):
        """播放音频文件 (优先直接硬件输出，避免 PulseAudio 路由问题)"""
        # aplay 直接输出到 ES8326 (card 2, 3.5mm 耳机/喇叭)
        if self._try_play(["aplay", "-D", self._audio_device, filepath, "-q"]):
            return True

        # paplay (PulseAudio)
        if self._has_pulse:
            if self._try_play(["paplay", filepath]):
                return True

        # aplay -D pulse
        if self._try_play(["aplay", "-D", "pulse", filepath, "-q"]):
            return True

        # aplay -D default (dmix)
        if self._try_play(["aplay", "-D", "default", filepath, "-q"]):
            return True

        # mpg123 (mp3 专用)
        ext = os.path.splitext(filepath)[1].lstrip(".")
        if ext == "mp3" and os.path.exists("/usr/bin/mpg123"):
            if self._try_play(["mpg123", "-q", filepath]):
                return True

        self.get_logger().warn(f"All playback methods failed for {filepath}")
        return False

    def _espeak(self, text):
        """espeak-ng 离线 TTS 回退"""
        espeak_bin = "espeak-ng" if os.path.exists("/usr/bin/espeak-ng") else "espeak"
        wav_path = "/tmp/_tts_espeak.wav"
        cmd = [
            espeak_bin, "-v", "zh",
            "-s", str(self._espeak_speed),
            "-a", str(self._espeak_volume),
            "-w", wav_path, text,
        ]
        self.get_logger().info(f"TTS espeak: '{text}'")
        try:
            result = subprocess.run(cmd, timeout=5, capture_output=True)
            if result.returncode != 0:
                self.get_logger().warn(f"espeak error: {result.stderr.decode()[:100]}")
                return
            if os.path.exists(wav_path):
                self._play_audio(wav_path)
        except subprocess.TimeoutExpired:
            self.get_logger().warn("espeak timeout")

    def _try_play(self, cmd, timeout=15):
        try:
            result = subprocess.run(cmd, timeout=timeout, capture_output=True)
            return result.returncode == 0
        except Exception:
            return False


def main(args=None):
    rclpy.init(args=args)
    node = TTSPlayerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
