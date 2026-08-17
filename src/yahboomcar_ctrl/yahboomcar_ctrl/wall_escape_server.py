#!/usr/bin/env python3
"""
WallEscape v5 — sampled short-horizon escape for Ackermann robots.

Key v4 changes over v3:
  1. 倒车后自动前进驶离 — 不再"倒完就停"，而是倒车创造空间后
     打方向前进驶离障碍物，真正脱困
  2. front_clear 阈值从 0.25m 提高到 0.5m — 0.25m 太小，
     车头刚离墙就认为脱困，重新前进又撞墙
  3. WIGGLE 策略改为微幅前后摆动 — 阿克曼不能原地旋转，
     vx=0 的 omega 指令无效；改为小幅倒退+转向+前进+转向
  4. escape 完成后不急着返回，确保前方至少 0.5m 安全距离
  5. 简化策略优先级：REVERSE_THEN_FWD > THREE_POINT > WIGGLE_FWD

Strategy:
  1. REVERSE_THEN_FWD — 标准脱困：倒车+转向→前进+反向转向驶离
  2. THREE_POINT — 前后都紧：三段式（倒→前→倒）
  3. WIGGLE_FWD — 所有方向紧：小幅摆动寻找出路
"""

import json
import math
import time
import threading
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from nav2_msgs.action import BackUp
from builtin_interfaces.msg import Duration
from tf2_ros import Buffer, TransformException, TransformListener
from rclpy.time import Time


class WallEscapeServer(Node):

    def __init__(self):
        super().__init__('wall_escape_server')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        # Speeds
        self.declare_parameter('rev_speed', 0.15)         # 倒车速度 m/s，与前进一致
        self.declare_parameter('fwd_speed', 0.15)          # 前进速度 m/s
        self.declare_parameter('steer_angle', 0.7)         # 转向角速度 rad/s
        self.declare_parameter('wheelbase', 0.1433)
        self.declare_parameter('max_steer_degrees', 30.0)
        self.declare_parameter('maneuver_distance', 0.20)
        self.declare_parameter('maneuver_cooldown', 5.0)
        # Distance thresholds
        self.declare_parameter('front_clear_dist', 0.50)   # 前方安全距离 m (v4: 脱困完成标准)
        self.declare_parameter('front_danger_dist', 0.25)  # 前方危险距离 m
        self.declare_parameter('rear_start_clearance', 0.45)  # 开始倒车所需后方净空 m
        self.declare_parameter('rear_stop_dist', 0.20)     # 倒车立即停止距离 m
        self.declare_parameter('side_safe_dist', 0.18)     # 侧方安全距离 m
        # Timeouts
        self.declare_parameter('max_reverse_time', 2.5)    # 单次倒车最长时长 s
        self.declare_parameter('max_reverse_distance', 0.30)  # 单次倒车最长距离 m
        self.declare_parameter('max_forward_time', 3.0)    # 单次前进最长时长 s
        self.declare_parameter('max_total_time', 30.0)     # 整个脱困最长时长 s
        self.declare_parameter('scan_timeout', 0.5)        # 激光数据最大允许延迟 s
        self.declare_parameter('side_fov', 0.7)            # 侧方扫描半角 rad

        self.declare_parameter('long_reverse_step', 0.25)
        self._scan_topic = self.get_parameter('scan_topic').value
        self._cmd_topic = self.get_parameter('cmd_vel_topic').value
        self._rev = max(0.18, float(self.get_parameter('rev_speed').value))
        self._fwd = max(0.18, float(self.get_parameter('fwd_speed').value))
        self._steer = self.get_parameter('steer_angle').value
        self._wheelbase = self.get_parameter('wheelbase').value
        self._max_steer_degrees = self.get_parameter('max_steer_degrees').value
        self._maneuver_distance = self.get_parameter('maneuver_distance').value
        self._maneuver_cooldown = self.get_parameter('maneuver_cooldown').value
        self._front_clear = self.get_parameter('front_clear_dist').value
        self._front_danger = self.get_parameter('front_danger_dist').value
        self._rear_start_clearance = self.get_parameter('rear_start_clearance').value
        self._rear_stop_dist = self.get_parameter('rear_stop_dist').value
        self._side_safe = self.get_parameter('side_safe_dist').value
        self._max_rev_time = max(
            8.0, float(self.get_parameter('max_reverse_time').value))
        self._max_rev_distance = max(
            1.20, float(self.get_parameter('max_reverse_distance').value))
        self._long_reverse_step = self.get_parameter('long_reverse_step').value
        self._max_fwd_time = self.get_parameter('max_forward_time').value
        self._max_total_time = self.get_parameter('max_total_time').value
        self._scan_timeout = self.get_parameter('scan_timeout').value
        self._side_fov = self.get_parameter('side_fov').value

        self._cmd_pub = self.create_publisher(Twist, self._cmd_topic, 10)

        self._latest_scan = None
        self._latest_scan_received_at = 0.0
        self._scan_lock = threading.Lock()
        self._plan_lock = threading.Lock()
        self._latest_plan = None
        self._latest_plan_at = 0.0
        self._active_target = None
        self._active_target_at = 0.0
        self._long_reverse_used_goal = ''
        self._direction_adjust_used_goal = ''
        self._guide_request_id = ''
        self._last_maneuver_direction = 0
        self._last_maneuver_at = 0.0
        self._scan_cb_group = ReentrantCallbackGroup()
        self.create_subscription(
            LaserScan, self._scan_topic, self._scan_cb, qos_profile_sensor_data,
            callback_group=self._scan_cb_group)
        self.create_subscription(
            Path, '/plan', self._plan_cb, 10,
            callback_group=self._scan_cb_group)
        self.create_subscription(
            PoseStamped, '/navigation/active_target', self._active_target_cb, 10,
            callback_group=self._scan_cb_group)
        self.create_subscription(
            String, '/guide/status', self._guide_status_cb, 10,
            callback_group=self._scan_cb_group)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._action_server = ActionServer(
            self,
            BackUp,
            'backup',
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=ReentrantCallbackGroup(),
        )

        self.get_logger().info(
            'WallEscape v5 ready. sampled trajectories, rev=' + str(self._rev) + 'm/s '
            'fwd=' + str(self._fwd) + 'm/s '
            'front_clear=' + str(self._front_clear) + 'm '
            'front_danger=' + str(self._front_danger) + 'm '
            'rear_start=' + str(self._rear_start_clearance) + 'm '
            'reverse_limit=' + str(self._max_rev_distance) + 'm '
            'max_total=' + str(self._max_total_time) + 's')

    def _scan_cb(self, msg):
        with self._scan_lock:
            self._latest_scan = msg
            self._latest_scan_received_at = time.monotonic()

    def _plan_cb(self, msg):
        if not msg.poses:
            return
        endpoint = msg.poses[-1].pose.position
        goal_key = '%.2f:%.2f' % (endpoint.x, endpoint.y)
        with self._plan_lock:
            if (self._latest_plan is not None and self._latest_plan.poses):
                previous = self._latest_plan.poses[-1].pose.position
                previous_key = '%.2f:%.2f' % (previous.x, previous.y)
                if previous_key != goal_key:
                    self._long_reverse_used_goal = ''
            self._latest_plan = msg
            self._latest_plan_at = time.monotonic()

    def _active_target_cb(self, msg):
        if msg.header.frame_id and msg.header.frame_id != 'map':
            return
        self._active_target = (
            float(msg.pose.position.x), float(msg.pose.position.y))
        self._active_target_at = time.monotonic()

    def _guide_status_cb(self, msg):
        try:
            status = json.loads(msg.data or '{}')
        except (TypeError, ValueError):
            return
        request_id = str(status.get('requestId') or '')
        if request_id and request_id != self._guide_request_id:
            self._guide_request_id = request_id
            self._long_reverse_used_goal = ''
            self._direction_adjust_used_goal = ''

    def _goal_cb(self, goal_request):
        self.get_logger().info('WallEscape: goal accepted')
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle):
        self.get_logger().info('WallEscape: cancel requested')
        return CancelResponse.ACCEPT

    # =====================================================================
    #  Main execution
    # =====================================================================

    def _execute_cb(self, goal_handle: ServerGoalHandle):
        result = BackUp.Result()
        start_time = time.monotonic()
        self.get_logger().warn('WallEscape v5: ENTERED')

        if self._wait_for_scan(timeout=self._scan_timeout) is None:
            self.get_logger().error('WallEscape: no fresh laser scan, refusing recovery motion')
            self._stop()
            elapsed = time.monotonic() - start_time
            result.total_elapsed_time = Duration(
                sec=int(elapsed), nanosec=int((elapsed % 1) * 1e9))
            goal_handle.abort()
            return result

        direction_adjustment = self._select_direction_adjustment()
        if direction_adjustment is not None:
            self._direction_adjust_used_goal = str(
                direction_adjustment.get('goal_key', ''))
            self.get_logger().warn(
                'WallEscape: using bounded reverse for heading adjustment')
            recovery_ok = self._execute_sampled_maneuver(
                goal_handle, direction_adjustment, start_time)
        elif self._front_is_clear():
            self.get_logger().info('WallEscape: turning arc is already clear')
            recovery_ok = True
        else:
            candidate = self._select_maneuver()
            if candidate is None:
                self.get_logger().error(
                    'WallEscape: no collision-free sampled trajectory; stopping')
                recovery_ok = False
            else:
                recovery_ok = self._execute_sampled_maneuver(
                    goal_handle, candidate, start_time)
        self._stop()
        elapsed = time.monotonic() - start_time
        result.total_elapsed_time = Duration(sec=int(elapsed), nanosec=int((elapsed % 1) * 1e9))
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif recovery_ok:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _scan_points(self):
        with self._scan_lock:
            scan = self._latest_scan
            received_at = self._latest_scan_received_at
        if (scan is None or
                time.monotonic() - received_at > self._scan_timeout or
                scan.angle_increment == 0.0):
            return []
        points = []
        for index, distance in enumerate(scan.ranges):
            if not (math.isfinite(distance) and
                    scan.range_min < distance < scan.range_max):
                continue
            angle = scan.angle_min + index * scan.angle_increment
            points.append((
                distance * math.cos(angle),
                distance * math.sin(angle)))
        return points

    def _sample_pose(self, signed_distance, steer_radians):
        curvature = math.tan(steer_radians) / max(self._wheelbase, 1e-4)
        if abs(curvature) < 1e-6:
            return signed_distance, 0.0, 0.0
        yaw = signed_distance * curvature
        return (
            math.sin(yaw) / curvature,
            (1.0 - math.cos(yaw)) / curvature,
            yaw)

    @staticmethod
    def _point_to_footprint_clearance(px, py, pose):
        x, y, yaw = pose
        dx = px - x
        dy = py - y
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        local_x = cos_yaw * dx + sin_yaw * dy
        local_y = -sin_yaw * dx + cos_yaw * dy

        # Nav2 footprint with an additional 4 cm recovery margin.
        front = 0.18
        rear = 0.16
        half_width = 0.14
        outside_x = max(local_x - front, -rear - local_x, 0.0)
        outside_y = max(abs(local_y) - half_width, 0.0)
        if outside_x == 0.0 and outside_y == 0.0:
            return 0.0
        return math.hypot(outside_x, outside_y)

    def _trajectory_metrics(self, velocity, steer_radians, distance):
        points = self._scan_points()
        if len(points) < 3:
            return None
        direction = 1.0 if velocity > 0.0 else -1.0
        steps = max(5, int(math.ceil(distance / 0.025)))
        min_clearance = float('inf')
        end_pose = (0.0, 0.0, 0.0)
        for step in range(1, steps + 1):
            signed_distance = direction * distance * step / steps
            pose = self._sample_pose(signed_distance, steer_radians)
            end_pose = pose
            for px, py in points:
                clearance = self._point_to_footprint_clearance(
                    px, py, pose)
                if clearance <= 0.0:
                    return None
                min_clearance = min(min_clearance, clearance)

        x, y, yaw = end_pose
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        front_clearance = float('inf')
        for px, py in points:
            dx = px - x
            dy = py - y
            local_x = cos_yaw * dx + sin_yaw * dy
            local_y = -sin_yaw * dx + cos_yaw * dy
            if local_x <= 0.0:
                continue
            if abs(math.atan2(local_y, local_x)) <= math.pi / 3:
                front_clearance = min(
                    front_clearance, math.hypot(local_x, local_y))
        return {
            'min_clearance': min(min_clearance, 3.0),
            'front_clearance': min(front_clearance, 3.0),
            'end_pose': end_pose,
        }

    def _sample_candidates(self, direction, distance):
        current_front = min(self._front_arc_min(), 3.0)
        candidates = []
        if direction < 0 and not self._rear_sector_has_coverage():
            return candidates
        velocity = self._rev * direction
        for requested_steer in (-30.0, -15.0, 0.0, 15.0, 30.0):
            steer_degrees = max(
                -self._max_steer_degrees,
                min(self._max_steer_degrees, requested_steer))
            steer_radians = math.radians(steer_degrees)
            metrics = self._trajectory_metrics(velocity, steer_radians, distance)
            if metrics is None:
                continue
            front_gain = metrics['front_clearance'] - current_front
            # A forward escape must create real room for an Ackermann turn.
            if direction > 0 and current_front < self._front_clear and front_gain < 0.08:
                continue
            score = (
                3.0 * front_gain +
                1.5 * metrics['min_clearance'] -
                0.10 * abs(steer_degrees) / 30.0)
            candidates.append({
                'velocity': velocity,
                'steer_radians': steer_radians,
                'steer_degrees': steer_degrees,
                'distance': distance,
                'score': score,
                **metrics,
            })
        return candidates

    def _current_goal(self):
        if (self._active_target is not None and
                time.monotonic() - self._active_target_at <= 300.0):
            goal_x, goal_y = self._active_target
            return goal_x, goal_y, '%.2f:%.2f' % (goal_x, goal_y)
        with self._plan_lock:
            plan = self._latest_plan
            age = time.monotonic() - self._latest_plan_at
        if plan is None or age > 15.0 or not plan.poses:
            return None
        pose = plan.poses[-1].pose.position
        key = '%.2f:%.2f' % (pose.x, pose.y)
        return float(pose.x), float(pose.y), key

    def _goal_in_base(self):
        goal = self._current_goal()
        if goal is None:
            return None
        try:
            transform = self._tf_buffer.lookup_transform(
                'map', 'base_footprint', Time())
        except TransformException:
            return None
        q = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        dx = goal[0] - transform.transform.translation.x
        dy = goal[1] - transform.transform.translation.y
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        return local_x, local_y, goal[2]

    def _select_direction_adjustment(self):
        """Use one short reverse arc when a target is clearly behind the car."""
        relative = self._goal_in_base()
        if relative is None:
            return None
        goal_x, goal_y, goal_key = relative
        distance = math.hypot(goal_x, goal_y)
        bearing = math.atan2(goal_y, goal_x)
        if (distance < 0.80 or abs(bearing) < math.radians(100.0) or
                goal_key == self._direction_adjust_used_goal or
                not self._can_start_reverse()):
            return None

        # This maneuver may move slightly toward a goal behind the vehicle,
        # but it is bounded and cannot become reverse tracking to the target.
        step = min(0.45, self._max_rev_distance, max(0.20, distance - 0.60))
        candidates = self._sample_candidates(-1, step)
        ranked = []
        for candidate in candidates:
            end_x, end_y, end_yaw = candidate['end_pose']
            remaining_x = goal_x - end_x
            remaining_y = goal_y - end_y
            after = abs(self._norm(
                math.atan2(remaining_y, remaining_x) - end_yaw))
            improvement = abs(bearing) - after
            if improvement < math.radians(12.0):
                continue
            ranked.append((
                after - 0.15 * candidate['min_clearance'], candidate))
        if not ranked:
            return None
        candidate = min(ranked, key=lambda item: item[0])[1]
        candidate['direction_adjust'] = True
        candidate['goal_key'] = goal_key
        return candidate

    def _reverse_moves_toward_goal(self, candidate):
        """Reject a long reverse that would become reverse goal tracking."""
        goal = self._current_goal()
        if goal is None:
            return True
        try:
            transform = self._tf_buffer.lookup_transform(
                'map', 'base_footprint', Time())
        except TransformException:
            return True
        q = transform.transform.rotation
        base_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        base_x = transform.transform.translation.x
        base_y = transform.transform.translation.y
        local_x, local_y, _ = candidate['end_pose']
        end_x = base_x + math.cos(base_yaw) * local_x - math.sin(base_yaw) * local_y
        end_y = base_y + math.sin(base_yaw) * local_x + math.cos(base_yaw) * local_y
        before = math.hypot(goal[0] - base_x, goal[1] - base_y)
        after = math.hypot(goal[0] - end_x, goal[1] - end_y)
        return after < before - 0.02

    def _select_maneuver(self):
        # Turning forward is always preferred. Reverse is recovery-only.
        forward = self._sample_candidates(
            1, min(self._maneuver_distance, self._fwd * self._max_fwd_time))
        if forward:
            best = max(forward, key=lambda item: item['score'])
            self.get_logger().warn(
                'WallEscape forward choice: steer=%sdeg distance=%sm' % (
                    round(best['steer_degrees'], 1), round(best['distance'], 2)))
            return best

        goal = self._current_goal()
        if goal is None or goal[2] == self._long_reverse_used_goal:
            self.get_logger().warn(
                'WallEscape: long reverse refused without a new navigation goal')
            return None
        step = min(self._long_reverse_step, self._max_rev_distance)
        reverse = [candidate for candidate in self._sample_candidates(-1, step)
                   if not self._reverse_moves_toward_goal(candidate)]
        if not reverse:
            self.get_logger().warn(
                'WallEscape: no safe reverse that moves away from the goal')
            return None
        best = max(reverse, key=lambda item: item['score'])
        best['long_reverse'] = True
        best['goal_key'] = goal[2]
        self.get_logger().warn(
            'WallEscape long reverse armed: steer=%sdeg step=%sm limit=%sm' % (
                round(best['steer_degrees'], 1), round(step, 2),
                round(self._max_rev_distance, 2)))
        return best
    def _execute_sampled_maneuver(self, goal_handle, candidate, start_time):
        if candidate.get('long_reverse'):
            return self._execute_long_reverse(goal_handle, candidate, start_time)
        velocity = candidate['velocity']
        steer_radians = candidate['steer_radians']
        distance = candidate['distance']
        duration = distance / max(abs(velocity), 1e-3)
        duration = min(
            duration,
            self._max_rev_time if velocity < 0 else self._max_fwd_time)
        omega = velocity * math.tan(steer_radians) / max(
            self._wheelbase, 1e-4)
        rate = self.create_rate(20)
        motion_start = time.monotonic()
        last_check = -1.0
        while time.monotonic() - motion_start < duration:
            if goal_handle.is_cancel_requested:
                self._stop()
                return False
            if time.monotonic() - start_time > self._max_total_time:
                self._stop()
                return False
            if not self._scan_is_fresh():
                self.get_logger().error(
                    'WallEscape: laser scan became stale; stopping')
                self._stop()
                return False
            elapsed = time.monotonic() - motion_start
            if elapsed - last_check >= 0.10:
                remaining = max(0.03, distance - abs(velocity) * elapsed)
                if self._trajectory_metrics(
                        velocity, steer_radians, remaining) is None:
                    self.get_logger().warn(
                        'WallEscape: sampled trajectory became unsafe; stopping')
                    self._stop()
                    return False
                last_check = elapsed
            if velocity < 0 and not self._rear_motion_safe():
                self.get_logger().warn(
                    'WallEscape: rear clearance reached stop threshold')
                self._stop()
                return False
            if velocity > 0 and self._front_arc_min() < self._front_danger:
                self.get_logger().warn(
                    'WallEscape: front arc reached stop threshold')
                self._stop()
                return False
            command = Twist()
            command.linear.x = velocity
            command.angular.z = omega
            self._cmd_pub.publish(command)
            rate.sleep()
        self._stop()
        self._last_maneuver_direction = 1 if velocity > 0 else -1
        self._last_maneuver_at = time.monotonic()
        return True

    def _execute_long_reverse(self, goal_handle, candidate, start_time):
        """Back out in short verified segments and replan as soon as turning fits."""
        goal_key = str(candidate.get('goal_key', ''))
        if not goal_key:
            return False
        self._long_reverse_used_goal = goal_key
        travelled = 0.0
        steer = candidate['steer_degrees']
        while travelled < self._max_rev_distance:
            if goal_handle.is_cancel_requested or not self._scan_is_fresh():
                return False
            if time.monotonic() - start_time > self._max_total_time:
                return False
            # Stop reversing as soon as a safe forward turn becomes possible.
            if self._sample_candidates(1, self._maneuver_distance):
                return True
            step = min(self._long_reverse_step, self._max_rev_distance - travelled)
            reverse = [item for item in self._sample_candidates(-1, step)
                       if not self._reverse_moves_toward_goal(item)]
            if not reverse:
                return False
            segment = min(reverse, key=lambda item: abs(item['steer_degrees'] - steer))
            if not self._execute_sampled_maneuver(goal_handle, segment, start_time):
                return False
            travelled += step
            steer = segment['steer_degrees']
        return bool(self._sample_candidates(1, self._maneuver_distance))

    # =====================================================================
    #  Strategy 1: Reverse then forward — 倒车+转向 → 前进+反向转向驶离
    #  这是最常用的脱困方式：先倒车离开障碍物，然后打方向前进驶离
    # =====================================================================

    def _reverse_then_forward(self, goal_handle, direction, rate, start_time):
        """
        Phase 1: 倒车+转向，直到前方距离 > front_danger
        Phase 2: 前进+反向转向，驶离障碍物
        """
        # ---- Phase 1: Reverse with steering ----
        self.get_logger().warn(
            '  REV: vx=' + str(-self._rev) +
            ' omega=' + str(round(direction * self._steer, 2)))
        if not self._can_start_reverse():
            self.get_logger().warn('  REV: rear scan is stale, invalid, or lacks clearance')
            return False
        rev_start = time.monotonic()
        reverse_duration = min(
            self._max_rev_time,
            self._max_rev_distance / max(abs(self._rev), 1e-3))
        while time.monotonic() - rev_start < reverse_duration:
            if goal_handle.is_cancel_requested:
                self._stop()
                return False
            if time.monotonic() - start_time > self._max_total_time:
                self._stop()
                return False

            front_min = self._front_center_min()
            front_arc_min = self._front_arc_min()
            rear_min = self._sector_min(math.pi * 5 / 6, -math.pi * 5 / 6)

            # 前方已经足够远 — 可以转前进
            if (front_min > self._front_danger * 1.5 and
                    front_arc_min > self._front_danger):
                self.get_logger().warn(
                    '  REV: front now at ' + str(round(front_min, 2)) +
                    'm, arc=' + str(round(front_arc_min, 2)) +
                    'm, switching to forward')
                break

            # 后方太近 — 停止倒车
            if not self._rear_motion_safe():
                self.get_logger().warn(
                    '  REV: rear scan unsafe (' + str(round(rear_min, 2)) + 'm), aborting')
                self._stop()
                return False

            # 继续倒车+转向
            t = Twist()
            t.linear.x = -self._rev
            t.angular.z = direction * self._steer
            self._cmd_pub.publish(t)
            rate.sleep()

        self._stop()

        # 如果倒车时间到了但前方还是很近，也尝试前进（可能需要换方向）
        front_min = self._front_center_min()
        front_arc_min = self._front_arc_min()
        if (front_min < self._front_danger or
                front_arc_min < self._front_danger):
            self.get_logger().warn(
                '  REV: front still close (' + str(round(front_min, 2)) +
                'm, arc=' + str(round(front_arc_min, 2)) +
                'm), trying opposite direction')
            direction = -direction  # 换方向

        # ---- Phase 2: Forward with opposite steering ----
        self.get_logger().warn(
            '  FWD: vx=' + str(self._fwd) +
            ' omega=' + str(round(-direction * self._steer, 2)))
        fwd_start = time.monotonic()
        while time.monotonic() - fwd_start < self._max_fwd_time:
            if goal_handle.is_cancel_requested:
                self._stop()
                return False
            if time.monotonic() - start_time > self._max_total_time:
                self._stop()
                return False

            front_min = self._front_center_min()
            front_arc_min = self._front_arc_min()

            # 前方安全距离足够 — 脱困成功
            if self._front_is_clear():
                self.get_logger().warn(
                    '  FWD: front clear (' + str(round(front_min, 2)) +
                    'm, arc=' + str(round(front_arc_min, 2)) +
                    'm), escape done')
                self._stop()
                return True

            # 前方又碰到障碍物 — 停止前进，回到主循环重新评估
            if front_arc_min < self._front_danger:
                self.get_logger().warn(
                    '  FWD: front arc blocked again (' +
                    str(round(front_arc_min, 2)) + 'm), stopping')
                self._stop()
                return True  # 回主循环重新评估

            # 继续前进+反向转向
            t = Twist()
            t.linear.x = self._fwd
            t.angular.z = -direction * self._steer
            self._cmd_pub.publish(t)
            rate.sleep()

        self._stop()
        self.get_logger().warn('  FWD: max forward time reached')
        return True  # 回主循环重新评估

    # =====================================================================
    #  Strategy 2: Three-point turn — 三段式掉头
    # =====================================================================

    def _three_point_turn(self, goal_handle, direction, rate, start_time):
        """
        P1: 倒车+转向 (1.2s)
        P2: 前进+反向转向 (1.0s) — 摆动车头
        P3: 倒车+轻微转向 — 退到安全距离
        """
        # Phase 1: Reverse toward open side
        self.get_logger().warn('  THREE_POINT P1: reverse + steer ' + str(direction))
        ok = self._timed_move(goal_handle, -self._rev, direction * self._steer,
                              1.2, rate, start_time)
        if not ok:
            return False

        if self._front_is_clear():
            self.get_logger().warn('  THREE_POINT: clear after P1')
            return True

        # Phase 2: Forward + opposite steer (swing the body around)
        self.get_logger().warn('  THREE_POINT P2: forward + opposite steer')
        ok = self._timed_move_with_front_check(
            goal_handle, self._fwd, -direction * self._steer,
            1.0, rate, start_time)
        if not ok:
            return False

        # Phase 3: Reverse again to back out
        self.get_logger().warn('  THREE_POINT P3: reverse to back out')
        ok = self._reverse_then_forward(goal_handle, direction * 0.5, rate, start_time)
        return ok

    # =====================================================================
    #  Strategy 3: Wiggle with forward motion — 小幅摆动寻找出路
    #  阿克曼不能原地旋转(vx=0,omega无效)，必须带前进/后退
    # =====================================================================

    def _wiggle_fwd(self, goal_handle, rate, start_time):
        """
        交替小幅倒退+转向和前进+反向转向，像摇车一样脱困
        """
        # 尝试左右两个方向
        for direction in [1, -1]:
            if goal_handle.is_cancel_requested:
                self._stop()
                return False
            if time.monotonic() - start_time > self._max_total_time:
                self._stop()
                return False

            side_label = 'LEFT' if direction > 0 else 'RIGHT'
            self.get_logger().warn('  WIGGLE_FWD: direction=' + side_label)

            # 小幅倒退+转向
            ok = self._timed_move(goal_handle, -self._rev * 0.6, direction * self._steer,
                                  0.8, rate, start_time)
            if not ok:
                return False

            # 检查是否脱困
            if self._front_is_clear():
                self.get_logger().warn('  WIGGLE_FWD: clear after reverse')
                return True

            # 前进+反向转向
            ok = self._timed_move_with_front_check(
                goal_handle, self._fwd * 0.7, -direction * self._steer,
                0.8, rate, start_time)
            if not ok:
                return False

            # 检查是否脱困
            if self._front_is_clear():
                self.get_logger().warn('  WIGGLE_FWD: clear after forward')
                return True

        self.get_logger().warn('  WIGGLE_FWD: still stuck after both directions')
        return True  # 回主循环继续尝试

    # =====================================================================
    #  Primitives
    # =====================================================================

    def _timed_move(self, goal_handle, vx, omega, duration, rate, start_time):
        """Publish vx/omega for duration seconds. Returns False if cancelled/timeout."""
        if vx < 0:
            if not self._can_start_reverse():
                self.get_logger().warn('  reverse primitive refused: rear is not verified clear')
                return False
            duration = min(
                duration,
                self._max_rev_time,
                self._max_rev_distance / max(abs(vx), 1e-3))
        end_t = time.monotonic() + duration
        while time.monotonic() < end_t:
            if goal_handle.is_cancel_requested:
                self._stop()
                return False
            if time.monotonic() - start_time > self._max_total_time:
                self._stop()
                return False
            if vx < 0 and not self._rear_motion_safe():
                self.get_logger().warn('  reverse primitive stopped: rear scan unsafe')
                self._stop()
                return False
            t = Twist()
            t.linear.x = vx
            t.angular.z = omega
            self._cmd_pub.publish(t)
            rate.sleep()
        self._stop()
        return True

    def _timed_move_with_front_check(self, goal_handle, vx, omega, duration, rate, start_time):
        """Like _timed_move but stops if front obstacle detected (for forward moves)."""
        end_t = time.monotonic() + duration
        while time.monotonic() < end_t:
            if goal_handle.is_cancel_requested:
                self._stop()
                return False
            if time.monotonic() - start_time > self._max_total_time:
                self._stop()
                return False
            # 前进时检查前方障碍物
            if vx > 0:
                front_min = self._front_arc_min()
                if front_min < self._front_danger:
                    self.get_logger().warn(
                        '  front arc blocked during fwd (' +
                        str(round(front_min, 2)) + 'm), stopping')
                    self._stop()
                    return True
            t = Twist()
            t.linear.x = vx
            t.angular.z = omega
            self._cmd_pub.publish(t)
            rate.sleep()
        self._stop()
        return True

    def _stop(self):
        self._cmd_pub.publish(Twist())

    # =====================================================================
    #  Laser analysis
    # =====================================================================

    def _wait_for_scan(self, timeout=0.3):
        """Wait for fresh laser data."""
        deadline = time.monotonic() + timeout
        r = self.create_rate(20)
        while time.monotonic() < deadline:
            with self._scan_lock:
                scan = self._latest_scan
                received_at = self._latest_scan_received_at
            if (scan is not None and len(scan.ranges) > 0 and
                    time.monotonic() - received_at <= self._scan_timeout):
                return scan
            r.sleep()
        return None

    def _scan_is_fresh(self):
        with self._scan_lock:
            scan = self._latest_scan
            received_at = self._latest_scan_received_at
        return (scan is not None and len(scan.ranges) > 0 and
                time.monotonic() - received_at <= self._scan_timeout)

    def _sector_stats(self, start_angle, end_angle):
        """Return nearest range, usable beam count, and covered beam count."""
        with self._scan_lock:
            scan = self._latest_scan
            received_at = self._latest_scan_received_at
        if (scan is None or len(scan.ranges) == 0 or
                time.monotonic() - received_at > self._scan_timeout or
                scan.angle_increment == 0.0):
            return float('inf'), 0, 0

        start = self._norm(start_angle)
        end = self._norm(end_angle)
        wraps = start > end
        nearest = float('inf')
        valid_count = 0
        covered_count = 0

        for index, distance in enumerate(scan.ranges):
            angle = self._norm(scan.angle_min + index * scan.angle_increment)
            inside = (angle >= start or angle <= end) if wraps else (start <= angle <= end)
            if not inside:
                continue
            covered_count += 1
            if (math.isfinite(distance) and scan.range_min < distance < scan.range_max):
                valid_count += 1
                nearest = min(nearest, distance)
            elif math.isinf(distance) and distance > 0:
                # Positive infinity is a valid clear-space return.
                valid_count += 1
        return nearest, valid_count, covered_count

    def _sector_min(self, start_angle, end_angle):
        """Get minimum range in a sector. Returns inf if no data."""
        return self._sector_stats(start_angle, end_angle)[0]

    def _front_center_min(self):
        return self._sector_min(-math.pi / 6, math.pi / 6)

    def _front_arc_min(self):
        # Include both front corners swept by a steering Ackermann chassis.
        return self._sector_min(-math.pi / 3, math.pi / 3)

    def _front_is_clear(self):
        return (
            self._front_center_min() > self._front_clear and
            self._front_arc_min() > self._front_danger)

    def _rear_stats(self):
        return self._sector_stats(math.pi * 5 / 6, -math.pi * 5 / 6)

    def _rear_sector_has_coverage(self):
        _, usable_count, covered_count = self._rear_stats()
        return covered_count >= 3 and usable_count >= 3

    def _can_start_reverse(self):
        if not self._scan_is_fresh():
            return False
        rear_min, valid_count, covered_count = self._rear_stats()
        return (covered_count >= 3 and valid_count >= 3 and
                rear_min > self._rear_start_clearance)

    def _rear_motion_safe(self):
        if not self._scan_is_fresh():
            return False
        rear_min, valid_count, covered_count = self._rear_stats()
        return (covered_count >= 3 and valid_count >= 3 and
                rear_min > self._rear_stop_dist)

    def _norm(self, a):
        while a < -math.pi:
            a += 2 * math.pi
        while a >= math.pi:
            a -= 2 * math.pi
        return a


def main():
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    rclpy.init()
    node = WallEscapeServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
