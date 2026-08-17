#!/usr/bin/env python3
"""Single-writer velocity arbiter for the Ackermann base.

Every producer publishes to a source topic.  Only this node publishes the
final /cmd_vel command consumed by the motor driver, so a delayed automatic
publisher cannot fight a manual joystick command.
"""

import json
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Empty, String


class MotionArbiter(Node):
    def __init__(self):
        super().__init__('motion_arbiter')
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('manual_timeout', 0.35)
        self.declare_parameter('auto_timeout', 0.40)
        self.declare_parameter('emergency_hold', 0.60)

        self._manual_timeout = float(self.get_parameter('manual_timeout').value)
        self._auto_timeout = float(self.get_parameter('auto_timeout').value)
        self._emergency_hold = float(self.get_parameter('emergency_hold').value)
        self._commands = {}
        self._manual_active = False
        self._gesture_mode_active = False
        self._emergency_until = 0.0
        self._last_source = 'idle'

        source_topics = {
            'manual': '/cmd_vel_manual',
            'escape': '/cmd_vel_escape',
            'nav': '/cmd_vel_nav',
            'follow': '/cmd_vel_follow',
            'gesture': '/cmd_vel_gesture',
            'voice': '/cmd_vel_voice',
        }
        for source, topic in source_topics.items():
            self.create_subscription(
                Twist, topic,
                lambda message, name=source: self._command_cb(name, message),
                20)
        self.create_subscription(String, '/user_control', self._user_control_cb, 20)
        self.create_subscription(String, '/motion/gesture_mode', self._gesture_mode_cb, 10)
        self.create_subscription(Empty, '/motion/emergency_stop', self._emergency_cb, 10)
        self._pub = self.create_publisher(
            Twist, str(self.get_parameter('output_topic').value), 20)
        self._status_pub = self.create_publisher(
            String, '/motion/arbiter_status', 10)
        self.create_timer(0.02, self._publish_selected)
        self.create_timer(0.50, self._publish_status)
        self.get_logger().info(
            'Motion arbiter ready: manual > escape > gesture session > nav > follow > voice')

    def _command_cb(self, source, message):
        self._commands[source] = (message, time.monotonic())

    def _user_control_cb(self, message):
        active = str(message.data or '').strip().lower() == 'active'
        self._manual_active = active
        if active:
            # Do not keep any old automatic command alive during a takeover.
            self._emergency_until = max(self._emergency_until, time.monotonic() + 0.08)

    def _gesture_mode_cb(self, message):
        """Gate navigation during an intentional hand-control takeover."""
        try:
            payload = json.loads(message.data or '{}')
            active = bool(payload.get('active'))
        except (TypeError, ValueError):
            active = str(message.data or '').strip().lower() == 'active'
        if active != self._gesture_mode_active:
            self.get_logger().info(
                'Gesture takeover ' + ('enabled' if active else 'released'))
        self._gesture_mode_active = active

    def _emergency_cb(self, _message):
        self._emergency_until = time.monotonic() + self._emergency_hold

    def _fresh(self, source, now, timeout=None):
        item = self._commands.get(source)
        if item is None:
            return None
        command, received_at = item
        if now - received_at > (timeout if timeout is not None else self._auto_timeout):
            return None
        return command

    def _select(self, now):
        if now < self._emergency_until:
            return Twist(), 'emergency'
        if self._manual_active:
            return self._fresh('manual', now, self._manual_timeout) or Twist(), 'manual'
        escape = self._fresh('escape', now)
        if escape is not None:
            return escape, 'escape'
        if self._gesture_mode_active:
            # A gesture mode is an explicit operator takeover.  Do not allow a
            # still-running Nav2 controller to move the vehicle between hand
            # frames or after the hand leaves the camera view.
            return self._fresh('gesture', now) or Twist(), 'gesture'
        for source in ('nav', 'follow', 'gesture', 'voice'):
            command = self._fresh(source, now)
            if command is not None:
                return command, source
        return Twist(), 'idle'

    def _publish_selected(self):
        command, source = self._select(time.monotonic())
        self._pub.publish(command)
        if source != self._last_source:
            self.get_logger().info('Motion source: ' + source)
            self._last_source = source

    def _publish_status(self):
        status = String()
        status.data = json.dumps({
            'source': self._last_source,
            'manualActive': self._manual_active,
            'gestureModeActive': self._gesture_mode_active,
            'emergencyActive': time.monotonic() < self._emergency_until,
            'at': int(time.time() * 1000),
        })
        self._status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = MotionArbiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
