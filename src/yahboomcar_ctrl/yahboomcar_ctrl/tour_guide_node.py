#!/usr/bin/env python3
"""Nav2-backed single-point and multi-stop exhibition guide controller."""

import json
import math
import re
import threading
import time
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty, String


ACTIVE_STATES = {
    "starting", "navigating", "explaining", "waiting_next",
    "waiting_clearance",
}
PAUSABLE_STATES = {
    "starting", "navigating", "explaining", "waiting_clearance",
}


class TourGuideNode(Node):

    def __init__(self):
        super().__init__("tour_guide")
        self.declare_parameter("navigation_timeout", 180.0)
        self.declare_parameter("advance_delay", 1.0)
        # Saved point yaw remains display metadata. Guide completion is positional.
        self.declare_parameter("arrival_distance", 0.18)

        self._action = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self._status_pub = self.create_publisher(String, "/guide/status", 10)
        self._legacy_nav_pub = self.create_publisher(String, "/nav_status", 10)
        self._tts_pub = self.create_publisher(String, "/tts_text", 10)
        self._tts_stop_pub = self.create_publisher(Empty, "/tts_stop", 10)
        self._emergency_stop_pub = self.create_publisher(
            Empty, "/motion/emergency_stop", 10)
        self._active_target_pub = self.create_publisher(
            PoseStamped, "/navigation/active_target", 10)
        self._global_clear = self.create_client(
            ClearEntireCostmap,
            "/global_costmap/clear_entirely_global_costmap")
        self._local_clear = self.create_client(
            ClearEntireCostmap,
            "/local_costmap/clear_entirely_local_costmap")
        self.create_subscription(String, "/guide/command", self._on_command, 10)
        self.create_subscription(String, "/tts_done", self._on_tts_done, 10)
        self.create_subscription(String, "/user_control", self._on_user_control, 10)
        self.create_subscription(PoseStamped, "/map_pose", self._on_map_pose, 10)
        self.create_subscription(
            String, "/navigation/human_blockage", self._on_human_blockage, 10)

        self._lock = threading.RLock()
        self._instance_id = "guide_" + uuid.uuid4().hex
        self._generation = 0
        self._request_id = ""
        self._route_id = ""
        self._map_name = ""
        self._session_id = ""
        self._waypoints = []
        self._index = 0
        self._state = "idle"
        self._reason = ""
        self._pause_context = ""
        self._expected_tts = ""
        self._goal_handle = None
        self._nav_timer = None
        self._advance_timer = None
        self._clearance_timer = None
        self._clearance_tts_guard = None
        self._narration_enabled = True
        self._auto_advance = True
        self._advance_mode = "auto"
        self._advance_delay = 1.0
        self._map_pose = None
        self._map_pose_at = 0.0
        self._costmaps_cleared = False
        self._blockage_state = "clear"
        self._person_distance = 0.0
        self._clearance_prompt_count = 0
        self._heartbeat_count = 0
        # Runtime readiness means this controller can accept a command. The
        # real Nav2 action server is still verified with a bounded wait before
        # every goal; probing it from a heartbeat thread can block this RMW.
        self._nav_ready = True
        self._clearance_prompt = "前方有人，请让一下。"
        self._clearance_failure = "前方人员仍未让开，本次导航失败。"
        # Keep explicit references: some deployed rclpy builds may release an
        # unreferenced timer even though the node still owns its callback.
        self._arrival_timer = self.create_timer(
            0.10, self._check_position_arrival)
        self._heartbeat_timer = self.create_timer(
            1.0, self._publish_status)
        self.get_logger().info("Tour guide ready")
        self._publish_status()

    def _on_command(self, msg):
        try:
            command = json.loads(msg.data)
            action = str(command.get("action", "")).strip()
        except Exception as exc:
            self.get_logger().warn(f"Invalid guide command: {exc}")
            return

        if action in ("start_single", "start_route"):
            self._start(command, action)
        elif action == "pause":
            self._pause("user")
        elif action == "resume":
            self._resume()
        elif action == "retry":
            self._retry()
        elif action == "skip":
            self._skip()
        elif action == "next":
            self._next()
        elif action == "stop":
            self._stop("user")

    def _start(self, command, action):
        map_name = str(command.get("mapName", "")).strip()
        session_id = str(command.get("sessionId", "")).strip()
        if not map_name or not session_id:
            self._publish_transient_failure(
                str(command.get("requestId", "")),
                "navigation map session is not ready",
                map_name,
                session_id)
            return
        raw_waypoints = command.get("waypoints", [])
        if action == "start_single" and command.get("waypoint"):
            raw_waypoints = [command["waypoint"]]
        waypoints = []
        try:
            for raw in raw_waypoints:
                raw_map_name = str(raw.get("mapName", map_name)).strip()
                if raw_map_name != map_name:
                    self._publish_transient_failure(
                        str(command.get("requestId", "")),
                        "waypoint belongs to another map",
                        map_name,
                        session_id)
                    return
                if raw.get("calibrationState") == "needs_recalibration":
                    self._publish_transient_failure(
                        str(command.get("requestId", "")),
                        "waypoint needs recalibration")
                    return
                waypoints.append({
                    "id": str(raw.get("id", "")),
                    "name": str(raw.get("name", "点位")),
                    "x": float(raw.get("x", 0.0)),
                    "y": float(raw.get("y", 0.0)),
                    "yaw": float(raw.get("yaw", 0.0)),
                    "explainText": str(raw.get("explainText", "")).strip(),
                    "calibrationState": str(raw.get("calibrationState", "valid")),
                })
        except (TypeError, ValueError) as exc:
            self._publish_transient_failure(
                str(command.get("requestId", "")), f"invalid waypoint: {exc}")
            return
        if not waypoints:
            self._publish_transient_failure(
                str(command.get("requestId", "")), "route has no waypoints")
            return

        raw_config = command.get("guideConfig") or {}
        advance_mode = str(raw_config.get("advanceMode", "")).strip().lower()
        if advance_mode not in ("auto", "voice_confirm", "manual"):
            advance_mode = "auto" if raw_config.get("autoAdvance", True) is not False else "manual"
        try:
            advance_delay = max(0.0, min(10.0, float(raw_config.get("advanceDelay", 1.0))))
        except (TypeError, ValueError):
            advance_delay = 1.0

        with self._lock:
            self._cancel_timers()
            self._cancel_goal()
            self._tts_stop_pub.publish(Empty())
            self._generation += 1
            self._request_id = str(command.get("requestId") or uuid.uuid4())
            self._route_id = str(command.get("routeId", ""))
            self._map_name = map_name
            self._session_id = session_id
            self._waypoints = waypoints
            self._index = 0
            self._state = "starting"
            self._reason = ""
            self._pause_context = "navigating"
            self._expected_tts = ""
            self._narration_enabled = raw_config.get("narrationEnabled", True) is not False
            self._advance_mode = advance_mode
            self._auto_advance = advance_mode == "auto"
            self._advance_delay = advance_delay
            self._costmaps_cleared = False
            self._blockage_state = "clear"
            self._person_distance = 0.0
            self._clearance_prompt_count = 0
            generation = self._generation
            self._publish_status()
        self._send_current_goal(generation)

    def _send_current_goal(self, generation):
        with self._lock:
            if generation != self._generation or self._index >= len(self._waypoints):
                return
            waypoint = dict(self._waypoints[self._index])
            self._state = "starting"
            self._reason = ""
            self._pause_context = "navigating"
            self._publish_status()

        def wait_and_send():
            # RDK cold-start lifecycle activation can take about 25 seconds.
            # Keep one bounded wait and send the goal once; do not turn a slow
            # but healthy startup into a false navigation failure.
            if not self._action.wait_for_server(timeout_sec=40.0):
                self._fail(generation, "navigation action server unavailable")
                return
            self._clear_costmaps_once(generation)
            with self._lock:
                if generation != self._generation or self._state != "starting":
                    return
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = waypoint["x"]
            goal.pose.pose.position.y = waypoint["y"]
            # Do not make the stored point arrow a terminal heading requirement.
            # A forward-facing approach heading gives Hybrid-A* a usable quaternion
            # while the guide itself finishes as soon as it reaches the position.
            goal_yaw = self._approach_yaw(waypoint)
            goal.pose.pose.orientation.z = math.sin(goal_yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(goal_yaw / 2.0)
            target = PoseStamped()
            target.header = goal.pose.header
            target.pose = goal.pose.pose
            self._active_target_pub.publish(target)
            future = self._action.send_goal_async(
                goal,
                feedback_callback=lambda feedback_msg: self._on_navigation_feedback(
                    feedback_msg,
                    generation,
                    waypoint["x"],
                    waypoint["y"],
                ),
            )
            future.add_done_callback(
                lambda done_future: self._on_goal_response(done_future, generation))

        threading.Thread(target=wait_and_send, daemon=True).start()

    def _clear_costmaps_once(self, generation):
        with self._lock:
            if generation != self._generation or self._costmaps_cleared:
                return
            self._costmaps_cleared = True
        requested = False
        for client in (self._global_clear, self._local_clear):
            try:
                if client.wait_for_service(timeout_sec=0.6):
                    client.call_async(ClearEntireCostmap.Request())
                    requested = True
            except Exception as exc:
                self.get_logger().warn(f"Costmap clear request failed: {exc}")
        if requested:
            time.sleep(0.25)

    def _on_map_pose(self, msg):
        try:
            q = msg.pose.orientation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            with self._lock:
                self._map_pose = (float(msg.pose.position.x),
                                  float(msg.pose.position.y), yaw)
                self._map_pose_at = self.get_clock().now().nanoseconds / 1e9
        except (AttributeError, TypeError, ValueError):
            return

    def _check_position_arrival(self):
        """Complete by map position even when Nav2 feedback stalls."""
        with self._lock:
            if (self._state not in ("starting", "navigating") or
                    self._index >= len(self._waypoints) or
                    self._map_pose is None):
                return
            now = self.get_clock().now().nanoseconds / 1e9
            if now - self._map_pose_at > 0.6:
                return
            waypoint = self._waypoints[self._index]
            distance = math.hypot(
                self._map_pose[0] - waypoint["x"],
                self._map_pose[1] - waypoint["y"])
            threshold = max(
                0.02, float(self.get_parameter("arrival_distance").value))
            if distance > threshold:
                return
            self._generation += 1
            arrival_generation = self._generation
            self._cancel_nav_timer()
            self._cancel_goal()
            self.get_logger().info(
                f"Waypoint reached from map pose: {distance:.3f}m <= {threshold:.3f}m")
            self._arrived(arrival_generation)

    def _approach_yaw(self, waypoint):
        with self._lock:
            pose = self._map_pose
            age = self.get_clock().now().nanoseconds / 1e9 - self._map_pose_at
        if pose is not None and age <= 2.0:
            dx = float(waypoint["x"]) - pose[0]
            dy = float(waypoint["y"]) - pose[1]
            if math.hypot(dx, dy) > 0.02:
                return math.atan2(dy, dx)
            return pose[2]
        # The global goal checker ignores yaw; this is only a valid fallback
        # quaternion when localization feedback has not reached this node yet.
        return 0.0

    def _on_goal_response(self, future, generation):
        try:
            handle = future.result()
        except Exception as exc:
            self._fail(generation, f"goal send failed: {exc}")
            return
        with self._lock:
            if generation != self._generation:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                self._fail(generation, "navigation goal rejected")
                return
            self._goal_handle = handle
            self._state = "navigating"
            self._publish_status()
            timeout = float(self.get_parameter("navigation_timeout").value)
            self._nav_timer = threading.Timer(
                timeout, lambda: self._on_navigation_timeout(generation))
            self._nav_timer.daemon = True
            self._nav_timer.start()
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda done_future: self._on_navigation_result(done_future, generation))

    def _on_navigation_feedback(self, feedback_msg, generation, target_x, target_y):
        try:
            position = feedback_msg.feedback.current_pose.pose.position
            distance = math.hypot(position.x - target_x, position.y - target_y)
            threshold = max(
                0.02,
                float(self.get_parameter("arrival_distance").value),
            )
        except (AttributeError, TypeError, ValueError):
            return

        if distance > threshold:
            return

        with self._lock:
            if generation != self._generation or self._state not in ("starting", "navigating"):
                return

            # Invalidate callbacks from the canceled Nav2 goal before starting TTS.
            self._generation += 1
            arrival_generation = self._generation
            self._cancel_nav_timer()
            self._cancel_goal()
            self.get_logger().info(
                f"Waypoint reached by proximity: {distance:.3f}m <= {threshold:.3f}m")
            self._arrived(arrival_generation)

    def _on_navigation_result(self, future, generation):
        try:
            wrapped = future.result()
            status = wrapped.status
        except Exception as exc:
            self._fail(generation, f"navigation result error: {exc}")
            return
        with self._lock:
            if generation != self._generation:
                return
            self._cancel_nav_timer()
            self._goal_handle = None
            if status == GoalStatus.STATUS_SUCCEEDED:
                self._arrived(generation)
            elif self._state not in ("paused", "stopped"):
                labels = {
                    GoalStatus.STATUS_ABORTED: "navigation aborted",
                    GoalStatus.STATUS_CANCELED: "navigation canceled",
                }
                self._fail(generation, labels.get(status, f"navigation status {status}"))

    @staticmethod
    def _sanitize_tts_text(text):
        """清洗 TTS 文本，过滤混入的 JSON/代码内容，只保留自然语言。"""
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

    def _arrived(self, generation):
        if generation != self._generation or self._index >= len(self._waypoints):
            return
        waypoint = self._waypoints[self._index]
        raw_explanation = waypoint.get("explainText", "").strip() if self._narration_enabled else ""
        explanation = self._sanitize_tts_text(raw_explanation)
        # Leave the proximity-sensitive navigation states immediately. This
        # prevents a fresh /map_pose timer tick from completing the same stop
        # twice while auto-advance is waiting.
        self._state = "explaining"
        self._pause_context = "explaining"
        if explanation:
            self._expected_tts = explanation
            self._publish_status()
            msg = String()
            msg.data = explanation
            self._tts_pub.publish(msg)
        else:
            self._finish_stop(generation)

    def _on_tts_done(self, msg):
        with self._lock:
            if (self._state == "waiting_clearance" and
                    msg.data == self._clearance_prompt):
                self._cancel_clearance_tts_guard()
                self._schedule_clearance_check(self._generation)
                return
            if self._state != "explaining" or msg.data != self._expected_tts:
                return
            self._expected_tts = ""
            self._finish_stop(self._generation)

    def _finish_stop(self, generation):
        if generation != self._generation:
            return
        if self._index >= len(self._waypoints) - 1:
            self._state = "completed"
            self._reason = ""
            self._publish_status()
            return
        if self._auto_advance:
            self._schedule_advance(generation)
            return
        self._state = "waiting_next"
        self._pause_context = "navigating"
        self._reason = "next_confirmation" if self._advance_mode == "voice_confirm" else "manual_next"
        self._publish_status()

    def _schedule_advance(self, generation):
        self._cancel_advance_timer()
        delay = self._advance_delay
        self._advance_timer = threading.Timer(
            delay, lambda: self._advance(generation))
        self._advance_timer.daemon = True
        self._advance_timer.start()

    def _advance(self, generation):
        with self._lock:
            if generation != self._generation or self._state in ("paused", "stopped", "failed"):
                return
            self._index += 1
            if self._index >= len(self._waypoints):
                self._state = "completed"
                self._reason = ""
                self._publish_status()
                return
            self._state = "starting"
            self._publish_status()
        self._send_current_goal(generation)

    def _pause(self, reason):
        with self._lock:
            if self._state not in PAUSABLE_STATES:
                return
            previous = self._state
            self._generation += 1
            self._cancel_timers()
            self._cancel_goal()
            if previous in ("explaining", "waiting_clearance"):
                self._tts_stop_pub.publish(Empty())
            self._pause_context = "explaining" if previous == "explaining" else "navigating"
            self._state = "paused"
            self._reason = reason
            self._publish_status()

    def _resume(self):
        with self._lock:
            if self._state not in ("paused", "failed") or not self._waypoints:
                return
            self._generation += 1
            generation = self._generation
            self._reason = ""
            if self._pause_context == "explaining":
                raw_text = self._waypoints[self._index].get("explainText", "").strip()
                text = self._sanitize_tts_text(raw_text)
                if text:
                    self._state = "explaining"
                    self._expected_tts = text
                    self._publish_status()
                    msg = String()
                    msg.data = text
                    self._tts_pub.publish(msg)
                    return
            self._state = "starting"
            self._publish_status()
        self._send_current_goal(generation)

    def _retry(self):
        with self._lock:
            if self._state not in ("failed", "paused"):
                return
            self._pause_context = "navigating"
        self._resume()

    def _skip(self):
        with self._lock:
            if not self._waypoints or self._state in ("idle", "completed", "stopped"):
                return
            self._generation += 1
            generation = self._generation
            self._cancel_timers()
            self._cancel_goal()
            self._tts_stop_pub.publish(Empty())
            self._expected_tts = ""
            self._index += 1
            if self._index >= len(self._waypoints):
                self._state = "completed"
                self._reason = ""
                self._publish_status()
                return
            self._state = "starting"
            self._reason = ""
            self._publish_status()
        self._send_current_goal(generation)

    def _next(self):
        with self._lock:
            if self._state != "waiting_next":
                return
            generation = self._generation
        self._advance(generation)

    def _stop(self, reason):
        with self._lock:
            self._generation += 1
            self._cancel_timers()
            self._cancel_goal()
            self._tts_stop_pub.publish(Empty())
            self._expected_tts = ""
            self._state = "stopped"
            self._reason = reason
            self._publish_status()

    def _on_user_control(self, msg):
        if msg.data.strip().lower() == "active":
            self._pause("manual_control")

    def _on_human_blockage(self, msg):
        try:
            payload = json.loads(msg.data or "{}")
            state = str(payload.get("state", "clear"))
            distance = float(payload.get("distance", 0.0) or 0.0)
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        with self._lock:
            self._blockage_state = state
            self._person_distance = distance
            if self._state in ("starting", "navigating") and state == "blocked":
                waypoint = (
                    self._waypoints[self._index]
                    if self._index < len(self._waypoints) else None)
                arrival = float(self.get_parameter("arrival_distance").value)
                near_goal = bool(
                    waypoint and self._map_pose and
                    math.hypot(
                        waypoint["x"] - self._map_pose[0],
                        waypoint["y"] - self._map_pose[1]) <= arrival + 0.12)
                if not near_goal:
                    self._enter_clearance_wait()
                return
            if self._state == "waiting_clearance" and state == "clear":
                self._resume_after_clearance()
                return
            if self._state == "waiting_clearance":
                self._publish_status()

    def _enter_clearance_wait(self):
        self._generation += 1
        self._cancel_timers()
        self._cancel_goal()
        self._emergency_stop_pub.publish(Empty())
        self._tts_stop_pub.publish(Empty())
        self._state = "waiting_clearance"
        self._reason = "person_blocking_path"
        self._pause_context = "navigating"
        self._clearance_prompt_count = 0
        self._expected_tts = ""
        generation = self._generation
        self._publish_status()
        self._speak_clearance_prompt(generation)

    def _speak_clearance_prompt(self, generation):
        if generation != self._generation or self._state != "waiting_clearance":
            return
        self._clearance_prompt_count += 1
        self._expected_tts = self._clearance_prompt
        self._publish_status()
        message = String()
        message.data = self._clearance_prompt
        self._tts_pub.publish(message)
        self._cancel_clearance_tts_guard()
        self._clearance_tts_guard = threading.Timer(
            8.0, lambda: self._schedule_clearance_check(generation))
        self._clearance_tts_guard.daemon = True
        self._clearance_tts_guard.start()

    def _schedule_clearance_check(self, generation):
        with self._lock:
            if generation != self._generation or self._state != "waiting_clearance":
                return
            self._cancel_clearance_timer()
            self._clearance_timer = threading.Timer(
                5.0, lambda: self._clearance_check(generation))
            self._clearance_timer.daemon = True
            self._clearance_timer.start()

    def _clearance_check(self, generation):
        with self._lock:
            if generation != self._generation or self._state != "waiting_clearance":
                return
            if self._blockage_state == "clear":
                self._resume_after_clearance()
                return
            if self._clearance_prompt_count < 3:
                self._speak_clearance_prompt(generation)
                return
            self._state = "failed"
            self._reason = "person_blocked_after_3_prompts"
            self._pause_context = "navigating"
            self._expected_tts = self._clearance_failure
            self._publish_status()
            message = String()
            message.data = self._clearance_failure
            self._tts_pub.publish(message)

    def _resume_after_clearance(self):
        if self._state != "waiting_clearance":
            return
        self._generation += 1
        generation = self._generation
        self._cancel_clearance_timers()
        self._tts_stop_pub.publish(Empty())
        self._blockage_state = "clear"
        self._person_distance = 0.0
        self._expected_tts = ""
        self._state = "starting"
        self._reason = "person_cleared"
        self._publish_status()
        self._send_current_goal(generation)

    def _on_navigation_timeout(self, generation):
        with self._lock:
            if generation != self._generation or self._state != "navigating":
                return
            self._cancel_goal()
        self._fail(generation, "navigation timeout")

    def _fail(self, generation, reason):
        with self._lock:
            if generation != self._generation:
                return
            self._cancel_timers()
            self._goal_handle = None
            self._state = "failed"
            self._reason = reason
            self._pause_context = "navigating"
            self._publish_status()

    def _cancel_goal(self):
        handle = self._goal_handle
        self._goal_handle = None
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass

    def _cancel_nav_timer(self):
        if self._nav_timer is not None:
            self._nav_timer.cancel()
            self._nav_timer = None

    def _cancel_advance_timer(self):
        if self._advance_timer is not None:
            self._advance_timer.cancel()
            self._advance_timer = None

    def _cancel_clearance_timer(self):
        if self._clearance_timer is not None:
            self._clearance_timer.cancel()
            self._clearance_timer = None

    def _cancel_clearance_tts_guard(self):
        if self._clearance_tts_guard is not None:
            self._clearance_tts_guard.cancel()
            self._clearance_tts_guard = None

    def _cancel_clearance_timers(self):
        self._cancel_clearance_timer()
        self._cancel_clearance_tts_guard()

    def _cancel_timers(self):
        self._cancel_nav_timer()
        self._cancel_advance_timer()
        self._cancel_clearance_timers()

    def _status_payload(self):
        waypoint = self._waypoints[self._index] if self._index < len(self._waypoints) else {}
        next_waypoint = (
            self._waypoints[self._index + 1]
            if self._index + 1 < len(self._waypoints)
            else {}
        )
        wait_reason = self._reason if self._state == "waiting_next" else ""
        return {
            "instanceId": self._instance_id,
            "aliveAt": int(time.time() * 1000),
            "navReady": bool(self._nav_ready),
            "requestId": self._request_id,
            "state": self._state,
            "routeId": self._route_id,
            "mapName": self._map_name,
            "sessionId": self._session_id,
            "waypointId": waypoint.get("id", ""),
            "waypointName": waypoint.get("name", ""),
            "index": min(self._index, len(self._waypoints)),
            "total": len(self._waypoints),
            "reason": self._reason,
            "advanceMode": self._advance_mode,
            "waitReason": wait_reason,
            "nextWaypointId": next_waypoint.get("id", ""),
            "nextWaypointName": next_waypoint.get("name", ""),
            "promptCount": self._clearance_prompt_count,
            "promptTotal": 3,
            "blockageReason": (
                "person" if self._state == "waiting_clearance" else ""),
            "personDistance": round(float(self._person_distance), 2),
        }

    def _publish_status(self):
        try:
            payload = self._status_payload()
            msg = String()
            msg.data = json.dumps(payload, ensure_ascii=False)
            self._status_pub.publish(msg)
            legacy = String()
            legacy.data = json.dumps({
                "active": payload["state"] in ACTIVE_STATES,
                "done": payload["state"] in (
                    "completed", "failed", "stopped"),
                "state": payload["state"],
            })
            self._legacy_nav_pub.publish(legacy)
            self._heartbeat_count += 1
            if self._heartbeat_count <= 2:
                self.get_logger().info(
                    "Guide heartbeat published (%d)" %
                    self._heartbeat_count)
        except Exception as exc:
            self.get_logger().error(
                "Guide heartbeat publish failed: %s" % exc)

    def _publish_transient_failure(self, request_id, reason, map_name="", session_id=""):
        msg = String()
        msg.data = json.dumps({
            "requestId": request_id,
            "state": "failed",
            "routeId": "",
            "mapName": map_name,
            "sessionId": session_id,
            "waypointId": "",
            "waypointName": "",
            "index": 0,
            "total": 0,
            "reason": reason,
            "advanceMode": "",
            "waitReason": "",
            "nextWaypointId": "",
            "nextWaypointName": "",
        }, ensure_ascii=False)
        self._status_pub.publish(msg)

    def destroy_node(self):
        with self._lock:
            self._generation += 1
            self._cancel_timers()
            self._cancel_goal()
            self._tts_stop_pub.publish(Empty())
        self._action.destroy()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TourGuideNode()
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
