#!/usr/bin/env python3
"""Low-rate person blockage monitor for an active Nav2 path."""

import json
import math
import threading
import time
from collections import deque

import rclpy
from ai_msgs.msg import PerceptionTargets
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class NavigationHumanMonitor(Node):
    """Require camera, path, lidar and stalled motion before declaring a person block."""

    def __init__(self):
        super().__init__('navigation_human_monitor')
        self.declare_parameter('detection_topic', '/perception/detection/navigation_body')
        self.declare_parameter('image_width', 960.0)
        self.declare_parameter('camera_horizontal_fov', 1.0472)
        self.declare_parameter('person_confidence', 0.55)
        self.declare_parameter('min_distance', 0.4)
        self.declare_parameter('max_distance', 1.5)
        self.declare_parameter('path_bearing_tolerance', 0.38)
        self.declare_parameter('stall_seconds', 1.5)
        self.declare_parameter('clear_seconds', 1.0)
        self.declare_parameter('sensor_timeout', 0.8)

        self._lock = threading.RLock()
        self._scan = None
        self._scan_at = 0.0
        self._plan = []
        self._plan_at = 0.0
        self._pose = None
        self._pose_history = deque(maxlen=40)
        self._person = None
        self._person_at = 0.0
        self._candidate_since = 0.0
        self._clear_since = time.monotonic()
        self._state = 'clear'
        self._status_pub = self.create_publisher(
            String, '/navigation/human_blockage', 10)
        self.create_subscription(
            PerceptionTargets,
            str(self.get_parameter('detection_topic').value),
            self._detection_cb,
            qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Path, '/plan', self._plan_cb, 10)
        self.create_subscription(PoseStamped, '/map_pose', self._pose_cb, 10)
        self.create_timer(0.2, self._evaluate)
        self.get_logger().info('Navigation human blockage monitor ready')

    @staticmethod
    def _is_person(target):
        target_type = str(getattr(target, 'type', '')).strip().lower()
        return target_type in ('person', 'body', 'human', 'pedestrian')

    def _detection_cb(self, msg):
        width = float(self.get_parameter('image_width').value)
        fov = float(self.get_parameter('camera_horizontal_fov').value)
        threshold = float(self.get_parameter('person_confidence').value)
        candidates = []
        for target in msg.targets:
            if not self._is_person(target):
                continue
            for roi in target.rois:
                rect = roi.rect
                confidence = float(roi.confidence)
                if confidence < threshold or rect.width < 12 or rect.height < 20:
                    continue
                center = (float(rect.x_offset) + float(rect.width) * 0.5) / width
                bearing = (0.5 - center) * fov
                candidates.append({
                    'bearing': bearing,
                    'confidence': confidence,
                    'centerOffset': abs(center - 0.5),
                })
        with self._lock:
            self._person = min(candidates, key=lambda item: item['centerOffset']) if candidates else None
            self._person_at = time.monotonic()

    def _scan_cb(self, msg):
        with self._lock:
            self._scan = msg
            self._scan_at = time.monotonic()

    def _plan_cb(self, msg):
        with self._lock:
            self._plan = [(float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses]
            self._plan_at = time.monotonic()

    def _pose_cb(self, msg):
        q = msg.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        now = time.monotonic()
        pose = (float(msg.pose.position.x), float(msg.pose.position.y), yaw)
        with self._lock:
            self._pose = pose
            self._pose_history.append((now, pose[0], pose[1]))
            while self._pose_history and now - self._pose_history[0][0] > 2.5:
                self._pose_history.popleft()

    @staticmethod
    def _angle_difference(a, b):
        return math.atan2(math.sin(a - b), math.cos(a - b))

    def _path_bearing(self, pose, plan):
        if pose is None or not plan:
            return None
        px, py, yaw = pose
        ahead = []
        for x, y in plan:
            dx, dy = x - px, y - py
            distance = math.hypot(dx, dy)
            if 0.35 <= distance <= 1.8:
                bearing = self._angle_difference(math.atan2(dy, dx), yaw)
                if abs(bearing) <= 1.2:
                    ahead.append((distance, bearing))
        return min(ahead, key=lambda item: item[0])[1] if ahead else None

    @staticmethod
    def _scan_distance(scan, bearing):
        if scan is None or not scan.ranges or abs(scan.angle_increment) < 1e-9:
            return None
        values = []
        half_window = math.radians(7.0)
        first = max(0, int((bearing - half_window - scan.angle_min) / scan.angle_increment))
        last = min(len(scan.ranges) - 1,
                   int((bearing + half_window - scan.angle_min) / scan.angle_increment))
        for index in range(first, last + 1):
            value = float(scan.ranges[index])
            if math.isfinite(value) and scan.range_min < value < scan.range_max:
                values.append(value)
        return min(values) if values else None

    def _has_progress(self, now, history):
        recent = [item for item in history if now - item[0] <= 1.5]
        if len(recent) < 2 or now - recent[0][0] < 1.3:
            return True
        return math.hypot(recent[-1][1] - recent[0][1], recent[-1][2] - recent[0][2]) >= 0.04

    def _publish(self, state, person_count=0, distance=0.0, confidence=0.0, blocked_for=0.0):
        payload = {
            'state': state,
            'personCount': int(person_count),
            'distance': round(float(distance or 0.0), 2),
            'confidence': round(float(confidence or 0.0), 3),
            'blockedFor': round(float(blocked_for or 0.0), 1),
            'at': int(time.time() * 1000),
        }
        message = String()
        message.data = json.dumps(payload, ensure_ascii=False)
        self._status_pub.publish(message)

    def _evaluate(self):
        now = time.monotonic()
        timeout = float(self.get_parameter('sensor_timeout').value)
        with self._lock:
            scan = self._scan if now - self._scan_at <= timeout else None
            plan = list(self._plan) if now - self._plan_at <= timeout * 2.0 else []
            pose = self._pose
            person = dict(self._person) if self._person and now - self._person_at <= timeout else None
            history = list(self._pose_history)

        path_bearing = self._path_bearing(pose, plan)
        distance = self._scan_distance(scan, person['bearing']) if person and scan else None
        in_corridor = bool(
            person and path_bearing is not None and
            abs(self._angle_difference(person['bearing'], path_bearing)) <=
            float(self.get_parameter('path_bearing_tolerance').value))
        range_ok = bool(
            distance is not None and
            float(self.get_parameter('min_distance').value) <= distance <=
            float(self.get_parameter('max_distance').value))
        candidate = in_corridor and range_ok and not self._has_progress(now, history)

        if candidate:
            self._clear_since = 0.0
            if self._candidate_since <= 0.0:
                self._candidate_since = now
            blocked_for = now - self._candidate_since
            state = ('blocked' if blocked_for >=
                     float(self.get_parameter('stall_seconds').value) else 'suspected')
            self._state = state
            self._publish(state, 1, distance, person['confidence'], blocked_for)
            return

        self._candidate_since = 0.0
        if self._clear_since <= 0.0:
            self._clear_since = now
        if self._state == 'blocked' and now - self._clear_since < float(
                self.get_parameter('clear_seconds').value):
            self._publish('suspected')
            return
        self._state = 'clear'
        self._publish('clear')


def main(args=None):
    rclpy.init(args=args)
    node = NavigationHumanMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
