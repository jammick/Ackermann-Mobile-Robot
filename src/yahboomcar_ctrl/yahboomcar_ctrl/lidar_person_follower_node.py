#!/usr/bin/env python3
"""Laser-only, single-target person following for the Ackermann.

The Astra camera on this chassis is intentionally aimed low for exhibition
recognition.  A camera/ReID follower therefore cannot reliably see a visitor.
This node binds a stable pair of leg-sized laser clusters in front of the car
and tracks only that pair.  It never selects a replacement target.
"""

import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String


class LidarPersonFollower(Node):
    def __init__(self):
        super().__init__('lidar_person_follower')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_follow')
        self.declare_parameter('desired_distance', 0.9)
        self.declare_parameter('max_speed', 0.18)
        self.declare_parameter('max_turn_rate', 0.70)
        self.declare_parameter('bind_samples', 6)

        self._desired_distance = float(self.get_parameter('desired_distance').value)
        self._max_speed = float(self.get_parameter('max_speed').value)
        self._max_turn_rate = float(self.get_parameter('max_turn_rate').value)
        self._bind_samples = int(self.get_parameter('bind_samples').value)
        self._lock = threading.RLock()
        self._scan = None
        self._scan_at = 0.0
        self._state = 'stopped'
        self._reason = '等待开始跟随'
        self._target = None
        self._target_at = 0.0
        self._bind_history = []
        self._user_active = False
        self._candidate_count = 0
        self._last_seen = 0.0

        self._cmd_pub = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, 10)
        self._status_pub = self.create_publisher(String, '/follow/status', 10)
        # YDLidar publishes sensor data as BEST_EFFORT. A default reliable
        # subscription is incompatible and silently receives no scans.
        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.create_subscription(
            LaserScan, self.get_parameter('scan_topic').value,
            self._scan_cb, scan_qos)
        self.create_subscription(String, '/follow/command', self._command_cb, 10)
        self.create_subscription(String, '/user_control', self._user_control_cb, 10)
        self.create_subscription(Empty, '/motion/emergency_stop', self._emergency_cb, 10)
        self.create_timer(0.10, self._control_tick)
        self.create_timer(0.50, self._publish_status)
        self.get_logger().info('Laser person follower ready: single target, no camera/ReID dependency')

    def _scan_cb(self, message):
        with self._lock:
            self._scan = message
            self._scan_at = time.monotonic()

    def _command_cb(self, message):
        try:
            payload = json.loads(message.data or '{}')
        except (TypeError, ValueError):
            payload = {'command': str(message.data or '')}
        command = str(payload.get('command') or payload.get('action') or '').lower()
        with self._lock:
            if command in ('bind', 'rebind'):
                self._state = 'binding'
                self._reason = '请让目标站在车前一到两米处'
                self._target = None
                self._target_at = 0.0
                self._bind_history = []
            elif command == 'pause':
                self._state = 'paused'
                self._reason = '跟随已暂停'
            elif command == 'resume':
                if self._target is not None:
                    self._state = 'tracking'
                    self._reason = '继续跟随已绑定目标'
                else:
                    self._state = 'binding'
                    self._reason = '请重新站到车前进行绑定'
            elif command == 'stop':
                self._clear_target('跟随已停止')
        if command == 'stop':
            self._stop()

    def _user_control_cb(self, message):
        active = str(message.data or '').strip().lower() == 'active'
        with self._lock:
            self._user_active = active
            if active and self._state not in ('stopped', 'paused'):
                self._state = 'paused'
                self._reason = '手动遥控已接管，请明确继续跟随'
        if active:
            self._stop()

    def _emergency_cb(self, _message):
        self._stop()

    @staticmethod
    def _point(angle, distance):
        return distance * math.cos(angle), distance * math.sin(angle)

    def _leg_pairs(self):
        with self._lock:
            scan, scan_at = self._scan, self._scan_at
        if scan is None or time.monotonic() - scan_at > 0.45:
            return [], False

        raw_clusters = []
        current = []
        previous = None
        for index, value in enumerate(scan.ranges):
            distance = float(value)
            angle = scan.angle_min + index * scan.angle_increment
            valid = (math.isfinite(distance) and
                     max(0.12, scan.range_min) < distance < min(3.5, scan.range_max) and
                     abs(angle) <= math.radians(70.0))
            if not valid:
                if current:
                    raw_clusters.append(current)
                    current = []
                previous = None
                continue
            point = self._point(angle, distance)
            if previous is not None:
                gap = math.hypot(point[0] - previous[0], point[1] - previous[1])
                if gap > 0.075 + 0.035 * min(distance, math.hypot(*previous)):
                    if current:
                        raw_clusters.append(current)
                    current = []
            current.append(point)
            previous = point
        if current:
            raw_clusters.append(current)

        legs = []
        for cluster in raw_clusters:
            if len(cluster) < 2:
                continue
            xs = [point[0] for point in cluster]
            ys = [point[1] for point in cluster]
            x, y = sum(xs) / len(xs), sum(ys) / len(ys)
            width = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
            distance = math.hypot(x, y)
            if x > 0.25 and 0.04 <= width <= 0.40 and 0.45 <= distance <= 2.8:
                legs.append((x, y))

        candidates = []
        for index, left in enumerate(legs):
            for right in legs[index + 1:]:
                separation = math.hypot(left[0] - right[0], left[1] - right[1])
                if not 0.08 <= separation <= 0.70 or abs(left[0] - right[0]) > 0.35:
                    continue
                x, y = (left[0] + right[0]) / 2.0, (left[1] + right[1]) / 2.0
                distance = math.hypot(x, y)
                if 0.60 <= distance <= 2.5 and abs(y) <= 1.2:
                    candidates.append((x, y))
        # Some clothing or scan angles merge both legs into one cluster. This
        # remains safe only when it is the sole central candidate.
        if not candidates:
            for x, y in legs:
                if 0.60 <= math.hypot(x, y) <= 2.5 and abs(y) <= 0.8:
                    candidates.append((x, y))
        return candidates, True

    def _choose_binding_candidate(self, candidates):
        centered = [item for item in candidates if abs(item[1]) <= 0.55]
        if len(centered) != 1:
            return None
        return centered[0]

    def _control_tick(self):
        candidates, scan_ready = self._leg_pairs()
        now = time.monotonic()
        with self._lock:
            self._candidate_count = len(candidates)
            state = self._state
            user_active = self._user_active
            target = self._target

            if user_active or state in ('stopped', 'paused'):
                command = Twist()
            elif not scan_ready:
                self._state = 'lost'
                self._reason = '激光数据未就绪，已停车'
                command = Twist()
            elif state == 'binding':
                selected = self._choose_binding_candidate(candidates)
                if selected is None:
                    self._bind_history = []
                    self._reason = ('检测到多人，请只让目标站在车前中央'
                                    if len(candidates) > 1 else '未检测到目标，请站到车前一到两米处')
                else:
                    self._bind_history.append(selected)
                    self._bind_history = self._bind_history[-self._bind_samples:]
                    stable = all(
                        math.hypot(item[0] - selected[0], item[1] - selected[1]) <= 0.22
                        for item in self._bind_history)
                    if stable and len(self._bind_history) >= self._bind_samples:
                        self._target = selected
                        self._target_at = now
                        self._last_seen = now
                        self._state = 'tracking'
                        self._reason = '已绑定目标，正在跟随'
                    else:
                        self._reason = '正在采集目标位置 %d/%d' % (
                            len(self._bind_history), self._bind_samples)
                command = Twist()
            else:
                matched = None
                if target is not None:
                    matched = min(
                        candidates,
                        key=lambda item: math.hypot(item[0] - target[0], item[1] - target[1]),
                        default=None)
                    if matched is not None and math.hypot(
                            matched[0] - target[0], matched[1] - target[1]) <= 0.65:
                        self._target = (
                            0.65 * target[0] + 0.35 * matched[0],
                            0.65 * target[1] + 0.35 * matched[1])
                        self._target_at = now
                        self._last_seen = now
                        target = self._target
                if target is None or now - self._last_seen > 0.50:
                    self._state = 'lost'
                    self._reason = '目标丢失，已停车；请重新绑定'
                    command = Twist()
                else:
                    command = self._follow_command(target, scan_ready)
        self._cmd_pub.publish(command)

    def _follow_command(self, target, _scan_ready):
        distance = math.hypot(target[0], target[1])
        heading = math.atan2(target[1], target[0])
        if distance <= self._desired_distance:
            self._state = 'tracking'
            self._reason = '与目标距离合适'
            return Twist()
        if self._front_blocked(target):
            self._state = 'blocked'
            self._reason = '前方存在障碍物，已停车'
            return Twist()
        message = Twist()
        message.linear.x = min(
            self._max_speed,
            max(0.05, (distance - self._desired_distance) * 0.28))
        message.angular.z = max(
            -self._max_turn_rate,
            min(self._max_turn_rate, heading * 1.4))
        self._state = 'tracking'
        self._reason = '正在跟随已绑定目标'
        return message

    def _front_blocked(self, target):
        with self._lock:
            scan, scan_at = self._scan, self._scan_at
        if scan is None or time.monotonic() - scan_at > 0.45:
            return True
        target_distance = math.hypot(*target)
        for index, value in enumerate(scan.ranges):
            distance = float(value)
            if not math.isfinite(distance) or distance <= scan.range_min:
                continue
            angle = scan.angle_min + index * scan.angle_increment
            x, y = self._point(angle, distance)
            if x <= 0.05:
                continue
            corridor = 0.22 + 0.25 * min(x, 1.0)
            if abs(y) <= corridor and distance < min(0.52, target_distance - 0.18):
                return True
        return False

    def _clear_target(self, reason):
        self._state = 'stopped'
        self._reason = reason
        self._target = None
        self._target_at = 0.0
        self._last_seen = 0.0
        self._bind_history = []

    def _stop(self):
        self._cmd_pub.publish(Twist())

    def _publish_status(self):
        with self._lock:
            target = self._target
            distance = math.hypot(*target) if target else 0.0
            payload = {
                'state': self._state,
                'running': self._state != 'stopped',
                'reason': self._reason,
                'bindingProgress': min(len(self._bind_history), self._bind_samples),
                'bindingRequired': self._bind_samples,
                'distance': round(distance, 2),
                'identityConfidence': 1.0 if target else 0.0,
                'identityMode': 'lidar_leg_tracking',
                'candidateCount': self._candidate_count,
                'visiblePersonCount': 0,
                'reidPersonCount': 0,
                'depthValidCount': 0,
                'lidarDistanceValidCount': self._candidate_count,
                'distanceSource': 'lidar',
                'detectionFps': 10.0,
                'pipelineStage': 'lidar_leg_tracking',
                'cameraReady': False,
                'distanceReady': self._scan is not None and time.monotonic() - self._scan_at <= 0.45,
                'reidReady': False,
                'lidarReady': self._scan is not None and time.monotonic() - self._scan_at <= 0.45,
                'rejectReason': '' if target else 'no_lidar_target',
                'canResume': self._state in ('paused', 'blocked'),
                'at': int(time.time() * 1000),
            }
        message = String()
        message.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = LidarPersonFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
