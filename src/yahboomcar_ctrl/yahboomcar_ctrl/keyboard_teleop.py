#!/usr/bin/env python3
"""
R3 PLUS Keyboard Teleop -- Ackermann Mode

Controls:
  w/s      - forward / backward
  a/d      - steer left / right (no drive)
  q/e      - forward + left / forward + right
  z/c      - backward + left / backward + right
  r/f      - increase / decrease speed
  space    - emergency stop
  Esc      - quit

Release all keys → auto-stop after ~250ms
Steering: tap = nudge, hold = continuous, release = auto-return
Speed: ramped acceleration for smooth starts

Publisher: /cmd_vel (Twist)
"""

import math
import sys
import select
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String


SPEED_MIN  = 0.1
SPEED_MAX  = 1.5
SPEED_STEP = 0.1

STEER_MAX   = 30.0   # max steering angle (degrees)
STEER_RATE  = 2.0    # hold ramp (deg/tick)
STEER_TAP   = 2.0    # tap nudge (deg)
STEER_RETURN = 3.0   # auto-return (deg/tick)
TAP_FRAMES  = 3      # tap→hold threshold (frames)
ACCEL_RATE  = 0.06   # speed acceleration (m/s per tick)
STOP_FRAMES = 8      # empty reads before auto-stop
WHEELBASE   = 0.1433 # meters (MCU AKM_LENGTH=143.3mm)


MOVE_MAP = {
    'w': ( 1.0,  0.0),
    's': (-1.0,  0.0),
    'a': ( 0.0,  1.0),
    'd': ( 0.0, -1.0),
    'q': ( 1.0,  1.0),
    'e': ( 1.0, -1.0),
    'z': (-1.0,  1.0),
    'c': (-1.0, -1.0),
}


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__('keyboard_teleop')
        self.pub = self.create_publisher(Twist, '/cmd_vel_manual', 10)
        self.user_control_pub = self.create_publisher(String, '/user_control', 10)
        self.settings = termios.tcgetattr(sys.stdin)

        self._max_speed = 0.5           # user-adjustable target (m/s)
        self._target_speed = 0.0        # commanded speed (+1/-1 × _max_speed)
        self._target_steer = 0.0        # commanded steer (+1/-1 × STEER_MAX)
        self._current_speed = 0.0       # ramped output
        self._current_steer = 0.0       # ramped output
        self._key_frames = {}           # consecutive frames per key

        self.get_logger().info('R3PLUS Teleop started')
        self.get_logger().info('  w/s=fwd/back  q/e=fwd+turn  r/f=speed  Esc=quit')

    def get_key(self):
        """Read one keystroke from stdin."""
        tty.setraw(sys.stdin.fileno())
        r, _, _ = select.select([sys.stdin], [], [], 0.05)
        key = sys.stdin.read(1) if r else ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def set_target(self, x, th):
        self._target_speed = x * self._max_speed
        self._target_steer = th * STEER_MAX

    def publish_user_control(self, active):
        message = String()
        message.data = 'active' if active else 'idle'
        self.user_control_pub.publish(message)

    def adjust_speed(self, delta):
        self._max_speed = max(SPEED_MIN, min(SPEED_MAX, self._max_speed + delta))
        self.get_logger().info(f'Speed: {self._max_speed:.1f} m/s')

    def build_cmd(self) -> Twist:
        msg = Twist()

        # ---- speed ramp ----
        diff = self._target_speed - self._current_speed
        if abs(diff) < ACCEL_RATE:
            self._current_speed = self._target_speed
        elif diff > 0:
            self._current_speed += ACCEL_RATE
        else:
            self._current_speed -= ACCEL_RATE
        msg.linear.x = self._current_speed

        # ---- steer ramp + tap/hold (stored in degrees) ----
        target = self._target_steer
        curr = self._current_steer

        if target > 0:
            self._current_steer = min(curr + STEER_RATE, target)
        elif target < 0:
            self._current_steer = max(curr - STEER_RATE, target)
        else:
            # auto-return
            if abs(curr) < STEER_RETURN:
                self._current_steer = 0.0
            elif curr > 0:
                self._current_steer -= STEER_RETURN
            else:
                self._current_steer += STEER_RETURN

        # Convert steering angle (degrees) → angular velocity (rad/s)
        # Ackermann: omega = vx * tan(steer_rad) / wheelbase
        # When stationary (vx≈0), use direct mapping so user can preview steering
        steer_rad = math.radians(self._current_steer)
        if abs(self._current_speed) > 0.02:
            omega = self._current_speed * math.tan(steer_rad) / WHEELBASE
        else:
            # At rest: map steering angle to omega proportionally
            # 30 deg → ~3.0 rad/s (matches Nav2 max_angular_vel)
            omega = steer_rad * (3.0 / math.radians(STEER_MAX))
        msg.angular.z = omega
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleop()

    count = 0
    (x, th) = (0, 0)
    last_log = time.time()

    try:
        while rclpy.ok():
            key = node.get_key()
            # ... existing key handling ...

            if key in MOVE_MAP:
                (x, th) = MOVE_MAP[key]
                count = 0
            elif key == 'r':
                node.adjust_speed(+SPEED_STEP)
                count = 0
            elif key == 'f':
                node.adjust_speed(-SPEED_STEP)
                count = 0
            elif key == ' ':
                (x, th) = (0, 0)
                count = 0
            elif key == '\x1b' or key == '\x03':
                break
            else:
                count += 1
                if count > STOP_FRAMES:
                    (x, th) = (0, 0)

            node.set_target(x, th)
            command = node.build_cmd()
            node.publish_user_control(abs(command.linear.x) > 0.01 or abs(command.angular.z) > 0.01)
            node.pub.publish(command)
            rclpy.spin_once(node, timeout_sec=0.005)

            now = time.time()
            if now - last_log > 0.5:
                vx = node._current_speed
                st = node._current_steer
                if abs(vx) > 0.01 or abs(st) > 0.1:
                    omega = math.radians(st)
                    if abs(vx) > 0.02:
                        omega = vx * math.tan(math.radians(st)) / WHEELBASE
                    node.get_logger().info(f'vx={vx:+.2f} steer={st:+03.0f}° omega={omega:+.2f}rad/s')
                last_log = now

    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.publish_user_control(False)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, node.settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
