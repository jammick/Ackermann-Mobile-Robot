#!/usr/bin/env python3
"""
WallEscape v4 — practical wall escape for Ackermann robots.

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

import math
import time
import threading
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from nav2_msgs.action import BackUp
from builtin_interfaces.msg import Duration


class WallEscapeServer(Node):

    def __init__(self):
        super().__init__('wall_escape_server')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        # Speeds
        self.declare_parameter('rev_speed', 0.20)         # 倒车速度 m/s
        self.declare_parameter('fwd_speed', 0.15)          # 前进速度 m/s
        self.declare_parameter('steer_angle', 0.7)         # 转向角速度 rad/s
        # Distance thresholds
        self.declare_parameter('front_clear_dist', 0.50)   # 前方安全距离 m (v4: 脱困完成标准)
        self.declare_parameter('front_danger_dist', 0.25)  # 前方危险距离 m
        self.declare_parameter('rear_safe_dist', 0.12)     # 后方安全距离 m (倒车时后墙距离)
        self.declare_parameter('side_safe_dist', 0.18)     # 侧方安全距离 m
        # Timeouts
        self.declare_parameter('max_reverse_time', 4.0)    # 单次倒车最长时长 s
        self.declare_parameter('max_forward_time', 3.0)    # 单次前进最长时长 s
        self.declare_parameter('max_total_time', 30.0)     # 整个脱困最长时长 s
        self.declare_parameter('side_fov', 0.7)            # 侧方扫描半角 rad

        self._scan_topic = self.get_parameter('scan_topic').value
        self._cmd_topic = self.get_parameter('cmd_vel_topic').value
        self._rev = self.get_parameter('rev_speed').value
        self._fwd = self.get_parameter('fwd_speed').value
        self._steer = self.get_parameter('steer_angle').value
        self._front_clear = self.get_parameter('front_clear_dist').value
        self._front_danger = self.get_parameter('front_danger_dist').value
        self._rear_safe = self.get_parameter('rear_safe_dist').value
        self._side_safe = self.get_parameter('side_safe_dist').value
        self._max_rev_time = self.get_parameter('max_reverse_time').value
        self._max_fwd_time = self.get_parameter('max_forward_time').value
        self._max_total_time = self.get_parameter('max_total_time').value
        self._side_fov = self.get_parameter('side_fov').value

        self._cmd_pub = self.create_publisher(Twist, self._cmd_topic, 10)

        self._latest_scan = None
        self._scan_lock = threading.Lock()
        self._scan_cb_group = ReentrantCallbackGroup()
        self.create_subscription(
            LaserScan, self._scan_topic, self._scan_cb, qos_profile_sensor_data,
            callback_group=self._scan_cb_group)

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
            'WallEscape v4 ready. rev=' + str(self._rev) + 'm/s '
            'fwd=' + str(self._fwd) + 'm/s '
            'front_clear=' + str(self._front_clear) + 'm '
            'front_danger=' + str(self._front_danger) + 'm '
            'rear_safe=' + str(self._rear_safe) + 'm '
            'max_total=' + str(self._max_total_time) + 's')

    def _scan_cb(self, msg):
        with self._scan_lock:
            self._latest_scan = msg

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
        rate = self.create_rate(30)
        start_time = time.monotonic()
        self.get_logger().warn('WallEscape v4: ENTERED')

        # Wait briefly for fresh laser data
        self._wait_for_scan(timeout=0.3)

        attempt = 0
        max_attempts = 6  # 最多6轮脱困尝试

        while not goal_handle.is_cancel_requested:
            attempt += 1
            elapsed = time.monotonic() - start_time
            if elapsed > self._max_total_time:
                self.get_logger().warn('WallEscape: total timeout (' + str(round(elapsed, 1)) + 's)')
                break
            if attempt > max_attempts:
                self.get_logger().warn('WallEscape: max attempts (' + str(max_attempts) + ') reached')
                break

            # Analyze current situation
            front_min = self._sector_min(-math.pi / 6, math.pi / 6)
            rear_min = self._sector_min(math.pi * 5 / 6, -math.pi * 5 / 6)
            left_min = self._sector_min(math.pi / 2 - self._side_fov, math.pi / 2 + self._side_fov)
            right_min = self._sector_min(-math.pi / 2 - self._side_fov, -math.pi / 2 + self._side_fov)

            self.get_logger().info(
                '  attempt ' + str(attempt) + '/' + str(max_attempts) +
                ': front=' + str(round(front_min, 2)) +
                ' rear=' + str(round(rear_min, 2)) +
                ' L=' + str(round(left_min, 2)) +
                ' R=' + str(round(right_min, 2)) + 'm')

            # Already clear enough — escape complete
            if front_min > self._front_clear:
                self.get_logger().warn(
                    '  front already clear (' + str(round(front_min, 2)) +
                    'm > ' + str(self._front_clear) + 'm), escape complete')
                break

            # Choose best direction to steer toward (more open side)
            best_dir = 1 if left_min >= right_min else -1  # 1=LEFT, -1=RIGHT
            side_label = 'LEFT' if best_dir > 0 else 'RIGHT'

            # ---- Strategy 1: REVERSE_THEN_FWD ----
            # 标准脱困：倒车+转向创造空间，然后前进+反向转向驶离
            if rear_min > self._rear_safe:
                self.get_logger().warn(
                    '  STRATEGY: REVERSE_THEN_FWD → ' + side_label +
                    ' (rear safe=' + str(round(rear_min, 2)) + 'm)')
                ok = self._reverse_then_forward(goal_handle, best_dir, rate, start_time)
                if not ok:
                    break
                continue

            # ---- Strategy 2: THREE_POINT ----
            # 后方也受阻但侧方有空间 → 三段式
            if left_min > self._side_safe or right_min > self._side_safe:
                self.get_logger().warn(
                    '  STRATEGY: THREE_POINT → ' + side_label +
                    ' (rear blocked, side has space)')
                ok = self._three_point_turn(goal_handle, best_dir, rate, start_time)
                if not ok:
                    break
                continue

            # ---- Strategy 3: WIGGLE_FWD ----
            # 所有方向都很紧 → 小幅前后摆动+转向寻找出路
            self.get_logger().warn(
                '  STRATEGY: WIGGLE_FWD (all sides tight, attempting small movements)')
            ok = self._wiggle_fwd(goal_handle, rate, start_time)
            if not ok:
                break

        self._stop()
        elapsed = time.monotonic() - start_time
        result.total_elapsed_time = Duration(sec=int(elapsed), nanosec=int((elapsed % 1) * 1e9))
        goal_handle.succeed()
        return result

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
        rev_start = time.monotonic()
        reversed_enough = False
        while time.monotonic() - rev_start < self._max_rev_time:
            if goal_handle.is_cancel_requested:
                self._stop()
                return False
            if time.monotonic() - start_time > self._max_total_time:
                self._stop()
                return False

            front_min = self._sector_min(-math.pi / 6, math.pi / 6)
            rear_min = self._sector_min(math.pi * 5 / 6, -math.pi * 5 / 6)

            # 前方已经足够远 — 可以转前进
            if front_min > self._front_danger * 1.5:
                self.get_logger().warn(
                    '  REV: front now at ' + str(round(front_min, 2)) + 'm, switching to forward')
                reversed_enough = True
                break

            # 后方太近 — 停止倒车
            if rear_min < self._rear_safe * 0.5:
                self.get_logger().warn(
                    '  REV: rear very close (' + str(round(rear_min, 2)) + 'm), stopping')
                reversed_enough = True
                break

            # 继续倒车+转向
            t = Twist()
            t.linear.x = -self._rev
            t.angular.z = direction * self._steer
            self._cmd_pub.publish(t)
            rate.sleep()

        self._stop()

        # 如果倒车时间到了但前方还是很近，也尝试前进（可能需要换方向）
        front_min = self._sector_min(-math.pi / 6, math.pi / 6)
        if front_min < self._front_danger:
            self.get_logger().warn(
                '  REV: front still close (' + str(round(front_min, 2)) +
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

            front_min = self._sector_min(-math.pi / 6, math.pi / 6)

            # 前方安全距离足够 — 脱困成功
            if front_min > self._front_clear:
                self.get_logger().warn(
                    '  FWD: front clear (' + str(round(front_min, 2)) + 'm), escape done')
                self._stop()
                return True

            # 前方又碰到障碍物 — 停止前进，回到主循环重新评估
            if front_min < self._front_danger:
                self.get_logger().warn(
                    '  FWD: front blocked again (' + str(round(front_min, 2)) + 'm), stopping')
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

        front_min = self._sector_min(-math.pi / 6, math.pi / 6)
        if front_min > self._front_clear:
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
            front_min = self._sector_min(-math.pi / 6, math.pi / 6)
            if front_min > self._front_clear:
                self.get_logger().warn('  WIGGLE_FWD: clear after reverse')
                return True

            # 前进+反向转向
            ok = self._timed_move_with_front_check(
                goal_handle, self._fwd * 0.7, -direction * self._steer,
                0.8, rate, start_time)
            if not ok:
                return False

            # 检查是否脱困
            front_min = self._sector_min(-math.pi / 6, math.pi / 6)
            if front_min > self._front_clear:
                self.get_logger().warn('  WIGGLE_FWD: clear after forward')
                return True

        self.get_logger().warn('  WIGGLE_FWD: still stuck after both directions')
        return True  # 回主循环继续尝试

    # =====================================================================
    #  Primitives
    # =====================================================================

    def _timed_move(self, goal_handle, vx, omega, duration, rate, start_time):
        """Publish vx/omega for duration seconds. Returns False if cancelled/timeout."""
        end_t = time.monotonic() + duration
        while time.monotonic() < end_t:
            if goal_handle.is_cancel_requested:
                self._stop()
                return False
            if time.monotonic() - start_time > self._max_total_time:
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
                front_min = self._sector_min(-math.pi / 6, math.pi / 6)
                if front_min < self._front_danger:
                    self.get_logger().warn(
                        '  front blocked during fwd (' + str(round(front_min, 2)) + 'm), stopping')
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
            if scan is not None and len(scan.ranges) > 0:
                return scan
            r.sleep()
        return None

    def _sector_min(self, start_angle, end_angle):
        """Get minimum range in a sector. Returns inf if no data."""
        with self._scan_lock:
            scan = self._latest_scan
        if scan is None or len(scan.ranges) == 0:
            return float('inf')

        ranges = scan.ranges
        a_min = scan.angle_min
        a_inc = scan.angle_increment

        sa = self._norm(start_angle)
        ea = self._norm(end_angle)
        i0 = int((sa - a_min) / a_inc)
        i1 = int((ea - a_min) / a_inc)
        if i0 > i1:
            i0, i1 = i1, i0
        i0 = max(0, min(len(ranges) - 1, i0))
        i1 = max(0, min(len(ranges) - 1, i1))

        min_r = float('inf')
        for i in range(i0, i1 + 1):
            r = ranges[i]
            if scan.range_min < r < scan.range_max and r < min_r:
                min_r = r
        return min_r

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
