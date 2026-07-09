#!/usr/bin/env python3
"""
person_follower_node.py — 人体跟随节点

订阅:
  /perception/detection/dosod  (ai_msgs/PerceptionTargets)  BPU 检测结果
  /camera/depth/image_raw      (sensor_msgs/Image)          深度图，算距离
  /depth_scan                  (sensor_msgs/LaserScan)       安全避障
  /user_control                (std_msgs/String)             用户手动控制信号

发布:
  /cmd_vel                     (geometry_msgs/Twist)        速度命令

状态机:
  IDLE          → 收到 person 检测 → TRACKING
  TRACKING      → 丢失 > lost_timeout → LOST
  LOST          → 重新检测 → TRACKING
  TRACKING      → 前方障碍物 < obstacle_min_dist → OBSTACLE_AVOID
  OBSTACLE_AVOID → 障碍清除 → TRACKING

用户遥控优先:
  收到 /user_control "active" → 暂停发布 cmd_vel，让用户摇杆控制
  收到 /user_control "idle"   → 恢复跟随

锁定策略 (基于位置最近邻，不依赖 track_id):
  dosod 的 track_id 不稳定，可能每帧重新分配。
  因此用位置最近邻匹配：每帧选离上一帧目标位置最近的人，
  位置偏移阈值 0.3m，超过则重新选最近的人。
"""

import threading
import time
from enum import Enum

import numpy as np
import rclpy
from ai_msgs.msg import PerceptionTargets
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String


class FollowState(Enum):
    IDLE = 0
    TRACKING = 1
    LOST = 2
    OBSTACLE_STOP = 3


class PersonFollowerNode(Node):
    def __init__(self):
        super().__init__('person_follower')

        # ---- 参数 ----
        self.declare_parameter('target_distance', 0.8)
        self.declare_parameter('max_linear_vel', 0.4)
        self.declare_parameter('max_angular_vel', 0.6)
        self.declare_parameter('kp_distance', 0.6)
        self.declare_parameter('ki_distance', 0.05)
        self.declare_parameter('kp_angular', 1.2)
        self.declare_parameter('lost_timeout', 2.0)
        self.declare_parameter('obstacle_min_dist', 0.3)
        self.declare_parameter('obstacle_warn_dist', 0.6)
        self.declare_parameter('min_track_distance', 0.4)
        self.declare_parameter('max_track_distance', 4.0)
        self.declare_parameter('score_threshold', 0.2)
        self.declare_parameter('camera_hfov', 1.047)
        self.declare_parameter('detect_image_width', 640)
        self.declare_parameter('detect_image_height', 480)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('detection_topic', '/perception/detection/dosod')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('scan_topic', '/depth_scan')
        self.declare_parameter('match_threshold', 0.3)
        self.declare_parameter('cx_deadzone', 0.05)
        self.declare_parameter('wz_rate_limit', 0.3)
        self.declare_parameter('debug', True)

        self._target_dist = self.get_parameter('target_distance').value
        self._max_vx = self.get_parameter('max_linear_vel').value
        self._max_wz = self.get_parameter('max_angular_vel').value
        self._kp_d = self.get_parameter('kp_distance').value
        self._ki_d = self.get_parameter('ki_distance').value
        self._kp_a = self.get_parameter('kp_angular').value
        self._lost_timeout = self.get_parameter('lost_timeout').value
        self._obs_min = self.get_parameter('obstacle_min_dist').value
        self._obs_warn = self.get_parameter('obstacle_warn_dist').value
        self._min_track = self.get_parameter('min_track_distance').value
        self._max_track = self.get_parameter('max_track_distance').value
        self._score_th = self.get_parameter('score_threshold').value
        self._hfov = self.get_parameter('camera_hfov').value
        self._detect_w = self.get_parameter('detect_image_width').value
        self._detect_h = self.get_parameter('detect_image_height').value
        self._match_th = self.get_parameter('match_threshold').value
        self._debug = self.get_parameter('debug').value
        self._cx_deadzone = self.get_parameter('cx_deadzone').value
        self._wz_rate_limit = self.get_parameter('wz_rate_limit').value

        # ---- 状态 ----
        self._state = FollowState.IDLE
        self._last_seen_time = 0.0
        self._last_target = None
        self._last_cx = None
        self._last_wz = 0.0

        # ---- 用户遥控优先 ----
        self._user_active = False

        # ---- PI 控制积分项 ----
        self._dist_err_integral = 0.0
        self._integral_max = 0.5

        # ---- 深度图缓存 ----
        self._depth_lock = threading.Lock()
        self._latest_depth = None
        self._depth_time = 0.0
        self._depth_w = 320
        self._depth_h = 240
        self._depth_unit_mm = True
        self._bridge = CvBridge()

        # ---- scan 缓存 ----
        self._scan_lock = threading.Lock()
        self._latest_scan = None

        cb_group = ReentrantCallbackGroup()

        # ---- 订阅 ----
        # dosod 和 scan 用 BEST_EFFORT (tros 标准)
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        # astra_camera 深度图用 RELIABLE 发布，必须用 RELIABLE 订阅
        depth_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(
            PerceptionTargets,
            self.get_parameter('detection_topic').value,
            self._detection_cb,
            sensor_qos,
            callback_group=cb_group,
        )
        self.create_subscription(
            Image,
            self.get_parameter('depth_topic').value,
            self._depth_cb,
            depth_qos,
            callback_group=cb_group,
        )
        self.create_subscription(
            LaserScan,
            self.get_parameter('scan_topic').value,
            self._scan_cb,
            sensor_qos,
            callback_group=cb_group,
        )

        # ---- 用户控制信号订阅 ----
        self.create_subscription(
            String, '/user_control', self._on_user_control, 10)

        # ---- 发布 ----
        self._cmd_pub = self.create_publisher(
            Twist,
            self.get_parameter('cmd_vel_topic').value,
            10,
        )

        # ---- 控制循环 20Hz ----
        self._dt = 0.05
        self.create_timer(self._dt, self._control_loop, callback_group=cb_group)

        self.get_logger().info(
            f'PersonFollower ready: target={self._target_dist}m '
            f'max_vx={self._max_vx} max_wz={self._max_wz} '
            f'kp_d={self._kp_d} ki_d={self._ki_d} kp_a={self._kp_a} '
            f'obs_min={self._obs_min} obs_warn={self._obs_warn} '
            f'deadzone={self._cx_deadzone} wz_rate={self._wz_rate_limit}'
        )

    # ================ 用户控制 ================

    def _on_user_control(self, msg):
        """用户手动控制信号：收到 'active' 时暂停跟随发布，'idle' 时恢复"""
        state = msg.data.strip()
        if state == "active":
            if not self._user_active:
                self.get_logger().info("User control active — pausing follow motion")
            self._user_active = True
        elif state == "idle":
            if self._user_active:
                self.get_logger().info("User control idle — follow motion resumed")
            self._user_active = False

    # ================ 回调 ================

    def _detection_cb(self, msg: PerceptionTargets):
        """处理 BPU 检测结果，基于位置最近邻匹配跟踪目标

        dosod 的 track_id 不稳定 (可能每帧重新分配)，
        因此不依赖 track_id 锁定，改用位置最近邻匹配:
          - 每帧找离上帧目标位置最近的人
          - 位置偏移 < match_threshold → 同一人，继续跟踪
          - 位置偏移 > match_threshold 或无上帧目标 → 选最近的人
        """
        now = time.monotonic()
        candidates = []

        for target in msg.targets:
            if target.type != 'person':
                continue
            for roi in target.rois:
                if roi.confidence < self._score_th:
                    continue
                rect = roi.rect
                if rect.width <= 0 or rect.height <= 0:
                    continue

                cx_norm = (rect.x_offset + rect.width / 2.0) / self._detect_w
                cx_norm = max(0.0, min(1.0, cx_norm))

                dist = self._estimate_distance(rect)

                if dist < self._min_track or dist > self._max_track:
                    continue

                candidates.append((roi.confidence, cx_norm, target.track_id, dist))

        if not candidates:
            if self._debug:
                n_targets = len(msg.targets)
                n_persons = sum(1 for t in msg.targets if t.type == 'person')
                n_filtered = 0
                for target in msg.targets:
                    if target.type != 'person':
                        continue
                    for roi in target.rois:
                        if roi.confidence < self._score_th:
                            continue
                        rect = roi.rect
                        if rect.width <= 0 or rect.height <= 0:
                            continue
                        dist = self._estimate_distance(rect)
                        n_filtered += 1
                        if n_filtered <= 2:
                            with self._depth_lock:
                                depth_ok = self._latest_depth is not None and (self.get_clock().now().nanoseconds / 1e9 - self._depth_time) < 0.5
                                unit_mm = self._depth_unit_mm
                            self.get_logger().info(
                                f'[DBG] person filtered: dist={dist:.3f}m '
                                f'cx={((rect.x_offset + rect.width / 2.0) / self._detect_w):.2f} '
                                f'conf={roi.confidence:.2f} '
                                f'depth_ok={depth_ok} unit_mm={unit_mm}'
                            )
                self.get_logger().info(
                    f'[DBG] detection_cb: {n_targets} targets, {n_persons} persons, '
                    f'{n_filtered} filtered, 0 candidates'
                )
            return

        best = None

        if self._last_cx is not None:
            # 最近邻匹配: 找离上帧目标 cx 最近的人
            min_offset = float('inf')
            nearest_same = None
            nearest_any = candidates[0]

            for c in candidates:
                score, cx, tid, dist = c
                offset = abs(cx - self._last_cx)
                if offset < min_offset:
                    min_offset = offset
                    nearest_same = c
                if dist < nearest_any[3]:
                    nearest_any = c

            if min_offset < self._match_th:
                # 位置偏移小 → 认为是同一个人
                best = nearest_same
            else:
                # 位置偏移大 → 目标可能切换，选最近的人
                best = nearest_any
                self.get_logger().info(
                    f'Target shifted (offset={min_offset:.2f}), '
                    f'switching to nearest at {best[3]:.1f}m'
                )
        else:
            # 无上帧目标 → 选最近的人
            best = min(candidates, key=lambda c: c[3])

        if best is not None:
            score, cx, tid, dist = best
            self._last_target = (cx, dist, tid)
            self._last_seen_time = now
            self._last_cx = cx

            if self._debug and self._state == FollowState.IDLE:
                self.get_logger().info(
                    f'[DBG] First detection: cx={cx:.2f} dist={dist:.2f}m tid={tid} '
                    f'score={score:.2f} (from {len(candidates)} candidates)'
                )

            if self._state == FollowState.IDLE:
                self.get_logger().info(f'Detected person, starting tracking')

    def _depth_cb(self, msg: Image):
        """缓存最新深度图，自动检测单位"""
        with self._depth_lock:
            try:
                self._latest_depth = self._bridge.imgmsg_to_cv2(
                    msg, desired_encoding='passthrough'
                )
                self._depth_h = msg.height
                self._depth_w = msg.width
                self._depth_time = self.get_clock().now().nanoseconds / 1e9
                self._depth_unit_mm = (msg.encoding in ('16UC1', 'mono16'))
            except Exception:
                pass

    def _scan_cb(self, msg: LaserScan):
        """缓存最新激光数据"""
        with self._scan_lock:
            self._latest_scan = msg

    # ================ 辅助 ================

    def _estimate_distance(self, rect) -> float:
        """从深度图取人体中心区域中位数作为距离 (单位: m)"""
        with self._depth_lock:
            if self._latest_depth is None:
                return float('inf')
            depth = self._latest_depth
            unit_mm = self._depth_unit_mm
            dw, dh = self._depth_w, self._depth_h

        sx = dw / self._detect_w
        sy = dh / self._detect_h

        cx = int((rect.x_offset + rect.width / 2.0) * sx)
        cy = int((rect.y_offset + rect.height / 2.0) * sy)
        w = max(5, int(rect.width * sx * 0.3))
        h = max(5, int(rect.height * sy * 0.3))

        x0 = max(0, cx - w // 2)
        y0 = max(0, cy - h // 2)
        x1 = min(dw, x0 + w)
        y1 = min(dh, y0 + h)

        roi = depth[y0:y1, x0:x1]
        valid = roi[np.isfinite(roi) & (roi > 0)]
        if valid.size == 0:
            return float('inf')

        dist = float(np.median(valid))
        if unit_mm:
            dist /= 1000.0
        return dist

    def _front_obstacle_dist(self) -> float:
        """前方 ±30° 最近距离"""
        with self._scan_lock:
            if self._latest_scan is None:
                return float('inf')
            scan = self._latest_scan

        fov = 0.52
        ranges = np.array(scan.ranges)
        n = len(ranges)
        angle_min = scan.angle_min
        angle_inc = scan.angle_increment

        if angle_inc <= 0 or n == 0:
            return float('inf')

        center_idx = int((-angle_min) / angle_inc)
        half_fov = int(fov / angle_inc)
        idx0 = max(0, center_idx - half_fov)
        idx1 = min(n, center_idx + half_fov + 1)

        front = ranges[idx0:idx1]
        valid = front[np.isfinite(front) & (front > scan.range_min) & (front < scan.range_max)]
        if valid.size == 0:
            return float('inf')
        return float(np.min(valid))

    # ================ 控制循环 ================

    def _control_loop(self):
        # 用户正在手动控制时，不发布跟随运动指令
        if self._user_active:
            return

        now = time.monotonic()

        if self._last_target is not None:
            cx, dist, tid = self._last_target

            # ---- 丢失检测 ----
            if now - self._last_seen_time > self._lost_timeout:
                if self._state != FollowState.LOST:
                    self.get_logger().info('Lost target, waiting...')
                self._state = FollowState.LOST
                self._stop()
                self._dist_err_integral = 0.0
                if now - self._last_seen_time > self._lost_timeout * 3:
                    self._last_target = None
                    self._last_cx = None
                    self._state = FollowState.IDLE
                return

            # ---- 前方障碍物 → 停车但允许转向 ----
            front_dist = self._front_obstacle_dist()

            if front_dist < self._obs_min:
                if self._state != FollowState.OBSTACLE_STOP:
                    self.get_logger().info(
                        f'Obstacle ahead {front_dist:.2f}m, stopping forward'
                    )
                self._state = FollowState.OBSTACLE_STOP

                cx_offset = cx - 0.5
                if abs(cx_offset) < self._cx_deadzone:
                    wz = 0.0
                else:
                    angle_err = cx_offset * self._hfov
                    wz = -self._kp_a * angle_err * 0.5
                wz = max(-self._max_wz * 0.5, min(self._max_wz * 0.5, wz))

                self._publish(0.0, wz)
                self._dist_err_integral = 0.0
                return

            # ---- 预警区: 减速 ----
            if front_dist < self._obs_warn:
                slow_ratio = (front_dist - self._obs_min) / (self._obs_warn - self._obs_min)
                slow_ratio = max(0.3, min(1.0, slow_ratio))
            else:
                slow_ratio = 1.0

            # ---- 正常跟踪 ----
            self._state = FollowState.TRACKING

            # PI 控制 — 距离
            dist_err = dist - self._target_dist
            self._dist_err_integral += dist_err * self._dt
            self._dist_err_integral = max(
                -self._integral_max, min(self._integral_max, self._dist_err_integral)
            )

            vx = self._kp_d * dist_err + self._ki_d * self._dist_err_integral

            # P 控制 — 角度 (带死区)
            cx_offset = cx - 0.5
            if abs(cx_offset) < self._cx_deadzone:
                wz = 0.0
            else:
                angle_err = cx_offset * self._hfov
                wz = -self._kp_a * angle_err

            # 角速度变化率限制 (防猛转)
            wz_delta = wz - self._last_wz
            max_delta = self._wz_rate_limit * self._dt
            if abs(wz_delta) > max_delta:
                wz = self._last_wz + max_delta * (1 if wz_delta > 0 else -1)
            self._last_wz = wz

            # 太近 → 停车 (不后退)
            if dist < self._min_track:
                vx = 0.0
                self._dist_err_integral = 0.0

            # clamp
            vx = max(0.0, min(self._max_vx, vx * slow_ratio))
            wz = max(-self._max_wz, min(self._max_wz, wz))

            if self._debug:
                self.get_logger().info(
                    f'[DBG] TRACKING: dist={dist:.2f}m cx={cx:.2f} '
                    f'vx={vx:.3f} wz={wz:.3f} front={front_dist:.2f}m'
                )

            self._publish(vx, wz)
        else:
            self._state = FollowState.IDLE
            self._stop()
            self._dist_err_integral = 0.0

    def _publish(self, vx: float, wz: float):
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        self._cmd_pub.publish(t)

    def _stop(self):
        self._publish(0.0, 0.0)


def main():
    rclpy.init()
    node = PersonFollowerNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info('PersonFollower shutting down')
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
