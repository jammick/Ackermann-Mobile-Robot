#!/usr/bin/env python3
"""Local music library, HTTP upload service and audio playback for Ackermann."""

import cgi
import json
import math
import os
import random
import re
import shutil
import signal
import subprocess
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlparse

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


PCM_RATE = 24000
MAX_FILE_BYTES = 50 * 1024 * 1024
MAX_LIBRARY_BYTES = 1024 * 1024 * 1024
ALLOWED_EXTENSIONS = {".mp3", ".wav"}
PLAY_MODES = {"list_loop", "single_loop", "shuffle"}


def normalize_name(value):
    return re.sub(r"\s+", " ", str(value or "").strip())


def name_key(value):
    return normalize_name(value).casefold()


class MusicPlayerNode(Node):

    def __init__(self):
        super().__init__("music_player")
        self.declare_parameter("library_dir", "/home/sunrise/ros_car/media/music")
        self.declare_parameter("http_port", 8091)
        self.declare_parameter(
            "audio_device", "plughw:CARD=duplexaudio,DEV=0")

        self._library_dir = os.path.abspath(os.path.expanduser(
            str(self.get_parameter("library_dir").value)))
        self._http_port = int(self.get_parameter("http_port").value)
        self._audio_device = str(self.get_parameter("audio_device").value)
        self._metadata_path = os.path.join(self._library_dir, "library.json")
        self._lock = threading.RLock()
        self._tracks = []
        self._state = "stopped"
        self._reason = ""
        self._current_id = ""
        self._position_base = 0.0
        self._started_at = 0.0
        self._volume = 70
        self._mode = "list_loop"
        self._user_paused = False
        self._focus_active = False
        self._focus_count = 0
        self._focus_owners = set()
        self._legacy_focus_count = 0
        self._resume_after_focus = False
        self._generation = 0
        self._decoder = None
        self._player = None
        self._http_server = None
        self._http_thread = None

        os.makedirs(self._library_dir, exist_ok=True)
        self._load_library()

        self._command_sub = self.create_subscription(
            String, "/music/command", self._on_command, 10)
        self._status_pub = self.create_publisher(String, "/music/status", 10)
        self._library_pub = self.create_publisher(String, "/music/library", 10)
        self._command_result_pub = self.create_publisher(
            String, "/music/command_result", 10)
        self._focus_srv = self.create_service(
            SetBool, "/music/audio_focus", self._on_audio_focus)
        self._focus_sub = self.create_subscription(
            String, "/audio/focus", self._on_audio_focus_message, 10)
        self._status_timer = self.create_timer(0.5, self._publish_status)
        self._library_timer = self.create_timer(5.0, self._publish_library)

        self._start_http_server()
        self._publish_library()
        self._publish_status()
        self.get_logger().info(
            f"Music player ready: tracks={len(self._tracks)}, port={self._http_port}, "
            f"device={self._audio_device}")

    # ---------- library ----------

    def _load_library(self):
        try:
            with open(self._metadata_path, "r", encoding="utf-8") as handle:
                data = json.load(handle)
            tracks = data.get("tracks", []) if isinstance(data, dict) else []
            self._volume = max(0, min(100, int(data.get("volume", 70))))
            mode = str(data.get("mode", "list_loop"))
            self._mode = mode if mode in PLAY_MODES else "list_loop"
        except (OSError, ValueError, TypeError):
            tracks = []
        clean = []
        used = set()
        for raw in tracks:
            if not isinstance(raw, dict):
                continue
            path = os.path.join(self._library_dir, os.path.basename(str(raw.get("fileName", ""))))
            key = name_key(raw.get("name"))
            if not key or key in used or not os.path.isfile(path):
                continue
            used.add(key)
            clean.append({
                "id": str(raw.get("id") or uuid.uuid4()),
                "name": normalize_name(raw.get("name")),
                "fileName": os.path.basename(path),
                "format": str(raw.get("format", "")).lower(),
                "size": int(raw.get("size", os.path.getsize(path))),
                "duration": float(raw.get("duration", 0.0)),
                "createdAt": int(raw.get("createdAt", int(time.time() * 1000))),
            })
        self._tracks = clean
        self._save_library()

    def _save_library(self):
        payload = {
            "version": 1,
            "volume": self._volume,
            "mode": self._mode,
            "tracks": self._tracks,
        }
        temp_path = self._metadata_path + ".part"
        with open(temp_path, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, ensure_ascii=False, indent=2)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temp_path, self._metadata_path)

    def _track_by_id(self, track_id):
        return next((item for item in self._tracks if item["id"] == str(track_id)), None)

    def _track_by_name(self, name):
        key = name_key(name)
        exact = next((item for item in self._tracks if name_key(item["name"]) == key), None)
        if exact:
            return exact
        candidates = [item for item in self._tracks
                      if key and (key in name_key(item["name"]) or name_key(item["name"]) in key)]
        return candidates[0] if len(candidates) == 1 else None

    def _name_conflict(self, name, exclude_id=""):
        key = name_key(name)
        return next((item for item in self._tracks
                     if item["id"] != str(exclude_id) and name_key(item["name"]) == key), None)

    def _library_size(self):
        return sum(int(item.get("size", 0)) for item in self._tracks)

    def _public_library(self):
        with self._lock:
            return {
                "tracks": [dict(item) for item in self._tracks],
                "volume": self._volume,
                "mode": self._mode,
                "totalBytes": self._library_size(),
                "maxBytes": MAX_LIBRARY_BYTES,
            }

    def add_upload(self, source, original_name, display_name=""):
        extension = os.path.splitext(str(original_name or ""))[1].lower()
        if extension not in ALLOWED_EXTENSIONS:
            raise ValueError("仅支持 MP3 和 WAV 文件")
        name = normalize_name(display_name or os.path.splitext(os.path.basename(original_name))[0])
        if not name:
            raise ValueError("曲目名称不能为空")

        with self._lock:
            if self._name_conflict(name):
                raise ValueError("曲目名称已存在")
            available = MAX_LIBRARY_BYTES - self._library_size()
            if available <= 0:
                raise ValueError("曲库空间已满")
            track_id = "track_" + uuid.uuid4().hex
            file_name = track_id + extension
            part_path = os.path.join(self._library_dir, file_name + ".part")
            final_path = os.path.join(self._library_dir, file_name)

        written = 0
        try:
            with open(part_path, "wb") as output:
                while True:
                    chunk = source.read(1024 * 1024)
                    if not chunk:
                        break
                    written += len(chunk)
                    if written > MAX_FILE_BYTES:
                        raise ValueError("单个音乐文件不能超过 50 MB")
                    if written > available:
                        raise ValueError("曲库剩余空间不足")
                    output.write(chunk)
                output.flush()
                os.fsync(output.fileno())
            if written <= 0:
                raise ValueError("上传文件为空")
            duration = self._probe_duration(part_path)
            if duration <= 0:
                raise ValueError("无法识别该音频文件")
            os.replace(part_path, final_path)
            track = {
                "id": track_id,
                "name": name,
                "fileName": file_name,
                "format": extension[1:],
                "size": written,
                "duration": duration,
                "createdAt": int(time.time() * 1000),
            }
            with self._lock:
                if self._name_conflict(name):
                    raise ValueError("曲目名称已存在")
                self._tracks.append(track)
                self._save_library()
            self._publish_library()
            return track
        except Exception:
            for path in (part_path, final_path):
                try:
                    if os.path.exists(path):
                        os.remove(path)
                except OSError:
                    pass
            raise

    def rename_track(self, track_id, new_name):
        new_name = normalize_name(new_name)
        if not new_name:
            raise ValueError("曲目名称不能为空")
        with self._lock:
            track = self._track_by_id(track_id)
            if not track:
                raise KeyError("曲目不存在")
            conflict = self._name_conflict(new_name, track["id"])
            if conflict:
                raise ValueError("曲目名称已存在")
            track["name"] = new_name
            self._save_library()
            result = dict(track)
        self._publish_library()
        self._publish_status()
        return result

    def delete_track(self, track_id):
        with self._lock:
            track = self._track_by_id(track_id)
            if not track:
                raise KeyError("曲目不存在")
            if self._current_id == track["id"]:
                self._stop_locked("deleted")
            self._tracks = [item for item in self._tracks if item["id"] != track["id"]]
            self._save_library()
            path = os.path.join(self._library_dir, track["fileName"])
        try:
            os.remove(path)
        except OSError:
            pass
        self._publish_library()
        self._publish_status()

    def _probe_duration(self, path):
        try:
            result = subprocess.run(
                ["ffprobe", "-v", "error", "-show_entries", "format=duration",
                 "-of", "default=noprint_wrappers=1:nokey=1", path],
                capture_output=True, text=True, timeout=15, check=False)
            value = float(result.stdout.strip())
            return round(value, 3) if math.isfinite(value) and value > 0 else 0.0
        except (OSError, ValueError, subprocess.TimeoutExpired):
            return 0.0

    # ---------- playback ----------

    def _current_track(self):
        return self._track_by_id(self._current_id)

    def _position_locked(self):
        position = self._position_base
        if self._state == "playing" and self._started_at > 0:
            position += max(0.0, time.monotonic() - self._started_at)
        track = self._current_track()
        if track:
            position = min(position, float(track.get("duration", position)))
        return max(0.0, position)

    def _terminate_pipeline_locked(self):
        decoder, player = self._decoder, self._player
        self._decoder = None
        self._player = None
        for proc in (player, decoder):
            if proc is None or proc.poll() is not None:
                continue
            try:
                proc.send_signal(signal.SIGTERM)
                proc.wait(timeout=1.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    @staticmethod
    def _pulse_sink():
        if not shutil.which("paplay") or not shutil.which("pactl"):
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
            if "r3plus_aec_sink" in sinks:
                return "r3plus_aec_sink"
            default = subprocess.run(
                ["pactl", "get-default-sink"],
                capture_output=True, text=True, timeout=3)
            name = default.stdout.strip() if default.returncode == 0 else ""
            return name if name in sinks else (sinks[0] if sinks else "")
        except Exception:
            return ""

    @staticmethod
    def _stderr_text(proc):
        if not proc or not proc.stderr:
            return ""
        try:
            return proc.stderr.read().decode(
                "utf-8", errors="replace").strip()
        except Exception:
            return ""

    def _start_pipeline_locked(self):
        track = self._current_track()
        if not track:
            self._state = "error"
            self._reason = "track not found"
            return False
        if self._focus_active:
            self._state = "paused_focus"
            self._resume_after_focus = True
            return True
        path = os.path.join(self._library_dir, track["fileName"])
        if not os.path.isfile(path):
            self._state = "error"
            self._reason = "audio file missing"
            return False
        gain = max(0.0, min(1.5, self._volume / 100.0))
        decoder_cmd = [
            "ffmpeg", "-v", "error", "-nostdin", "-ss", f"{self._position_base:.3f}",
            "-i", path, "-vn", "-af", f"volume={gain:.3f}",
            "-f", "s16le", "-acodec", "pcm_s16le", "-ar", str(PCM_RATE),
            "-ac", "1", "pipe:1",
        ]
        pulse_sink = self._pulse_sink()
        player_cmd = (
            [
                "paplay", "--device=" + pulse_sink, "--raw",
                "--format=s16le", "--rate=" + str(PCM_RATE),
                "--channels=1",
            ] if pulse_sink else [
                "aplay", "-q", "-D", self._audio_device, "-t", "raw",
                "-f", "S16_LE", "-r", str(PCM_RATE), "-c", "1",
            ])
        try:
            decoder = subprocess.Popen(
                decoder_cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                preexec_fn=os.setsid)
            player = subprocess.Popen(
                player_cmd, stdin=decoder.stdout, stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE, preexec_fn=os.setsid)
            if decoder.stdout:
                decoder.stdout.close()
            time.sleep(0.15)
            if decoder.poll() is not None or player.poll() is not None:
                for proc in (player, decoder):
                    if proc and proc.poll() is None:
                        proc.terminate()
                for proc in (player, decoder):
                    if proc:
                        try:
                            proc.wait(timeout=1.0)
                        except Exception:
                            proc.kill()
                detail = self._stderr_text(player) or self._stderr_text(decoder)
                raise RuntimeError(detail or "音频输出设备不可用")
        except Exception as exc:
            self._state = "error"
            self._reason = str(exc)
            return False
        self._decoder = decoder
        self._player = player
        self._state = "playing"
        self._reason = ""
        self._started_at = time.monotonic()
        self._generation += 1
        generation = self._generation
        threading.Thread(
            target=self._monitor_pipeline, args=(generation, decoder, player), daemon=True).start()
        return True

    def _monitor_pipeline(self, generation, decoder, player):
        player.wait()
        decoder.wait()
        player_error = self._stderr_text(player)
        decoder_error = self._stderr_text(decoder)
        with self._lock:
            if generation != self._generation or self._state != "playing":
                return
            self._position_base = self._position_locked()
            self._decoder = None
            self._player = None
            track = self._current_track()
            if track and self._position_base >= float(track.get("duration", 0)) - 1.0:
                self._advance_locked(1, natural=True)
            else:
                self._state = "error"
                self._reason = (
                    player_error or decoder_error or
                    "播放器意外退出")
            self._publish_status()

    def _pause_pipeline_locked(self, reason, user_pause=False):
        if self._state == "playing":
            self._position_base = self._position_locked()
        self._generation += 1
        self._terminate_pipeline_locked()
        self._started_at = 0.0
        self._state = "paused" if user_pause else "paused_focus"
        self._reason = reason
        if user_pause:
            self._user_paused = True
            self._resume_after_focus = False

    def _stop_locked(self, reason="user"):
        self._generation += 1
        self._terminate_pipeline_locked()
        self._state = "stopped"
        self._reason = reason
        self._current_id = ""
        self._position_base = 0.0
        self._started_at = 0.0
        self._user_paused = False
        self._resume_after_focus = False

    def _play_locked(self, track):
        self._generation += 1
        self._terminate_pipeline_locked()
        self._current_id = track["id"]
        self._position_base = 0.0
        self._started_at = 0.0
        self._user_paused = False
        self._resume_after_focus = self._focus_active
        return self._start_pipeline_locked()

    def _advance_locked(self, delta, natural=False):
        if not self._tracks:
            self._stop_locked("empty library")
            return False
        current_index = next(
            (index for index, item in enumerate(self._tracks) if item["id"] == self._current_id), -1)
        if natural and self._mode == "single_loop" and current_index >= 0:
            target = self._tracks[current_index]
        elif self._mode == "shuffle" and len(self._tracks) > 1:
            choices = [item for item in self._tracks if item["id"] != self._current_id]
            target = random.choice(choices)
        else:
            target = self._tracks[(current_index + delta) % len(self._tracks)]
        return self._play_locked(target)

    # ---------- ROS ----------

    def _on_command(self, msg):
        request_id = ""
        action = ""
        try:
            command = json.loads(msg.data)
            if not isinstance(command, dict):
                raise ValueError("command must be object")
            request_id = str(command.get("requestId", ""))
            action = str(command.get("action", "")).strip()
        except Exception as exc:
            self.get_logger().warn(f"Invalid music command: {exc}")
            self._publish_command_result(
                request_id, action, False, "invalid command: " + str(exc))
            return
        success = True
        message = ""
        try:
            with self._lock:
                if action == "play":
                    track = self._track_by_id(command.get("trackId", ""))
                    if not track and command.get("name"):
                        track = self._track_by_name(command.get("name"))
                    if not track and self._tracks:
                        track = self._tracks[0]
                    if not track:
                        raise ValueError("music library is empty")
                    if not self._play_locked(track):
                        raise RuntimeError(self._reason or "playback failed")
                elif action == "pause":
                    if self._state in ("playing", "paused_focus"):
                        self._pause_pipeline_locked("user", user_pause=True)
                elif action == "resume":
                    if not self._current_track():
                        raise ValueError("no current track")
                    self._user_paused = False
                    self._resume_after_focus = self._focus_active
                    if not self._start_pipeline_locked():
                        raise RuntimeError(self._reason or "resume failed")
                elif action == "stop":
                    self._stop_locked("user")
                elif action == "next":
                    if not self._advance_locked(1):
                        raise RuntimeError(self._reason or "next track failed")
                elif action == "previous":
                    if not self._advance_locked(-1):
                        raise RuntimeError(self._reason or "previous track failed")
                elif action == "set_volume":
                    if "volume" not in command:
                        raise ValueError("volume is required")
                    self._volume = max(0, min(100, int(command["volume"])))
                    was_playing = self._state == "playing"
                    if was_playing:
                        self._position_base = self._position_locked()
                        self._generation += 1
                        self._terminate_pipeline_locked()
                        self._started_at = 0.0
                        if not self._start_pipeline_locked():
                            raise RuntimeError(self._reason or "volume update failed")
                    self._save_library()
                elif action == "set_mode":
                    mode = str(command.get("mode", ""))
                    if mode not in PLAY_MODES:
                        raise ValueError("invalid play mode")
                    self._mode = mode
                    self._save_library()
                else:
                    raise ValueError("unknown command")
        except Exception as exc:
            success = False
            message = str(exc)
            with self._lock:
                self._reason = message
        self._publish_status()
        self._publish_library()
        self._publish_command_result(request_id, action, success, message)

    def _publish_command_result(self, request_id, action, success, message=""):
        result = {
            "requestId": str(request_id or ""),
            "success": bool(success),
            "action": str(action or ""),
            "message": str(message or ""),
            "status": self._status_payload(),
        }
        msg = String()
        msg.data = json.dumps(result, ensure_ascii=False)
        self._command_result_pub.publish(msg)

    def _on_audio_focus(self, request, response):
        with self._lock:
            if request.data:
                self._legacy_focus_count += 1
                self._apply_focus_locked()
                response.success = True
                response.message = "music paused for speech"
            else:
                self._legacy_focus_count = max(
                    0, self._legacy_focus_count - 1)
                self._apply_focus_locked()
                response.success = True
                response.message = (
                    "music focus released" if not self._focus_active
                    else "music focus still held")
        self._publish_status()
        return response

    def _on_audio_focus_message(self, msg):
        try:
            command = json.loads(msg.data or "{}")
            owner = str(command.get("owner") or "").strip()
            if not owner:
                raise ValueError("focus owner is required")
            acquire = bool(command.get("acquire"))
        except Exception as exc:
            self.get_logger().warn("Invalid audio focus command: %s" % exc)
            return
        with self._lock:
            if acquire:
                self._focus_owners.add(owner)
            else:
                self._focus_owners.discard(owner)
            self._apply_focus_locked()
        self._publish_status()

    def _apply_focus_locked(self):
        was_active = self._focus_active
        self._focus_count = len(self._focus_owners) + self._legacy_focus_count
        self._focus_active = self._focus_count > 0
        if self._focus_active and not was_active and self._state == "playing":
            self._resume_after_focus = True
            self._pause_pipeline_locked("speech", user_pause=False)
            return
        should_resume = (
            was_active and not self._focus_active
            and self._resume_after_focus
            and not self._user_paused
            and self._current_track())
        if not self._focus_active:
            self._resume_after_focus = False
        if should_resume:
            self._start_pipeline_locked()

    def _status_payload(self):
        with self._lock:
            track = self._current_track()
            return {
                "state": self._state,
                "trackId": track["id"] if track else "",
                "name": track["name"] if track else "",
                "position": round(self._position_locked(), 1),
                "duration": round(float(track.get("duration", 0.0)), 1) if track else 0.0,
                "volume": self._volume,
                "mode": self._mode,
                "reason": self._reason,
                "focusActive": self._focus_active,
                "focusCount": self._focus_count,
                "focusOwners": sorted(self._focus_owners),
            }

    def _publish_status(self):
        msg = String()
        msg.data = json.dumps(self._status_payload(), ensure_ascii=False)
        self._status_pub.publish(msg)

    def _publish_library(self):
        msg = String()
        msg.data = json.dumps(self._public_library(), ensure_ascii=False)
        self._library_pub.publish(msg)

    # ---------- HTTP ----------

    def _start_http_server(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            server_version = "AckermannMusic/1.0"

            def log_message(self, fmt, *args):
                node.get_logger().info("music-http " + (fmt % args))

            def _send_json(self, status, payload):
                body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Access-Control-Allow-Methods", "GET,POST,PUT,PATCH,DELETE,OPTIONS")
                self.send_header("Access-Control-Allow-Headers", "Content-Type")
                self.end_headers()
                self.wfile.write(body)

            def do_OPTIONS(self):
                self._send_json(200, {"success": True})

            def do_GET(self):
                path = urlparse(self.path).path
                if path == "/health":
                    tools = {
                        name: bool(shutil.which(name))
                        for name in ("ffmpeg", "ffprobe", "aplay", "paplay", "pactl")
                    }
                    ready = (
                        tools["ffmpeg"] and tools["ffprobe"] and
                        (tools["paplay"] or tools["aplay"]))
                    self._send_json(200 if ready else 503, {
                        "success": ready, "service": "music", "version": 1, "tools": tools})
                elif path == "/api/music/tracks":
                    self._send_json(200, {"success": True, **node._public_library()})
                else:
                    self._send_json(404, {"success": False, "message": "not found"})

            def do_POST(self):
                if urlparse(self.path).path != "/api/music/upload":
                    self._send_json(404, {"success": False, "message": "not found"})
                    return
                length = int(self.headers.get("Content-Length", "0") or 0)
                if length <= 0 or length > MAX_FILE_BYTES + 1024 * 1024:
                    self._send_json(413, {"success": False, "message": "文件大小无效或超过 50 MB"})
                    return
                content_type = self.headers.get("Content-Type", "")
                if "multipart/form-data" not in content_type:
                    self._send_json(400, {"success": False, "message": "需要 multipart/form-data"})
                    return
                try:
                    form = cgi.FieldStorage(
                        fp=self.rfile, headers=self.headers,
                        environ={"REQUEST_METHOD": "POST", "CONTENT_TYPE": content_type,
                                 "CONTENT_LENGTH": str(length)},
                        keep_blank_values=True)
                    file_item = form["file"] if "file" in form else None
                    if file_item is None or not getattr(file_item, "file", None):
                        raise ValueError("缺少音乐文件")
                    display_name = form.getfirst("name", "")
                    track = node.add_upload(file_item.file, file_item.filename, display_name)
                    self._send_json(201, {"success": True, "track": track})
                except ValueError as exc:
                    self._send_json(400, {"success": False, "message": str(exc)})
                except Exception as exc:
                    node.get_logger().error(f"Music upload failed: {exc}")
                    self._send_json(500, {"success": False, "message": "上传失败"})

            def do_PATCH(self):
                path = urlparse(self.path).path
                prefix = "/api/music/tracks/"
                if not path.startswith(prefix):
                    self._send_json(404, {"success": False, "message": "not found"})
                    return
                try:
                    length = min(int(self.headers.get("Content-Length", "0") or 0), 64 * 1024)
                    payload = json.loads(self.rfile.read(length).decode("utf-8"))
                    track = node.rename_track(unquote(path[len(prefix):]), payload.get("name", ""))
                    self._send_json(200, {"success": True, "track": track})
                except KeyError as exc:
                    self._send_json(404, {"success": False, "message": str(exc)})
                except (ValueError, TypeError, json.JSONDecodeError) as exc:
                    self._send_json(400, {"success": False, "message": str(exc)})

            def do_PUT(self):
                self.do_PATCH()

            def do_DELETE(self):
                path = urlparse(self.path).path
                prefix = "/api/music/tracks/"
                if not path.startswith(prefix):
                    self._send_json(404, {"success": False, "message": "not found"})
                    return
                try:
                    node.delete_track(unquote(path[len(prefix):]))
                    self._send_json(200, {"success": True})
                except KeyError as exc:
                    self._send_json(404, {"success": False, "message": str(exc)})

        self._http_server = ThreadingHTTPServer(("0.0.0.0", self._http_port), Handler)
        self._http_thread = threading.Thread(
            target=self._http_server.serve_forever, daemon=True)
        self._http_thread.start()

    def destroy_node(self):
        if self._http_server:
            self._http_server.shutdown()
            self._http_server.server_close()
        with self._lock:
            self._stop_locked("shutdown")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MusicPlayerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
