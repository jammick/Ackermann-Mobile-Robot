#!/usr/bin/env python3

import time

import rclpy
from ai_msgs.msg import PerceptionTargets
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


GESTURE_THUMB_UP = 2
GESTURE_MUTE = 4
GESTURE_PALM = 5
GESTURE_THUMB_LEFT = 12
GESTURE_THUMB_RIGHT = 13


class GestureRemapNode(Node):
    """Map recognized static gestures to Ackermann velocity commands."""

    def __init__(self):
        super().__init__("gesture_remap")
        self.declare_parameter(
            "input_topic", "/hobot_hand_gesture_detection")
        self.declare_parameter("output_topic", "/cmd_vel_gesture")
        self.declare_parameter("move_speed", 0.5)
        self.declare_parameter("turn_speed", 0.5)
        self.declare_parameter("hold_frames", 2)
        # Navigation's shared visual pipeline intentionally runs at a modest
        # rate.  A timeout shorter than one frame interval made every valid
        # hand result expire before it could control the chassis.
        self.declare_parameter("lost_timeout", 1.0)
        self.declare_parameter("min_confidence", 0.0)

        input_topic = str(self.get_parameter("input_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        self._move_speed = float(self.get_parameter("move_speed").value)
        self._turn_speed = float(self.get_parameter("turn_speed").value)
        self._hold_frames = max(
            1, int(self.get_parameter("hold_frames").value))
        self._lost_timeout = max(
            0.1, float(self.get_parameter("lost_timeout").value))
        self._min_confidence = float(
            self.get_parameter("min_confidence").value)

        self._publisher = self.create_publisher(Twist, output_topic, 10)
        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._status_pub = self.create_publisher(
            String, '/gesture/status', status_qos)
        self.create_subscription(
            PerceptionTargets, input_topic, self._on_gestures, 10)
        self.create_subscription(String, '/user_control', self._on_user_control, 10)
        self.create_timer(0.1, self._watchdog)
        self.create_timer(0.5, self._publish_status)

        self._candidate = None
        self._candidate_frames = 0
        self._active_gesture = None
        self._last_valid_at = 0.0
        self._last_message_at = 0.0
        self._last_gesture = None
        self._stopped = False
        self._user_active = False
        self._publish_stop()
        # A page can attach after the overlay is ready. Retain a ready state so
        # it does not wait for a gesture before enabling its controls.
        self._publish_status()

        self.get_logger().info(
            "Gesture remap ready: ThumbUp=forward, Palm=backward, "
            "ThumbLeft/ThumbRight=turn, Mute=stop")

    def _on_user_control(self, message):
        self._user_active = str(message.data or '').strip().lower() == 'active'
        if self._user_active:
            self._candidate = None
            self._candidate_frames = 0
            self._publish_stop()

    @staticmethod
    def _hand_area(target):
        areas = [
            int(roi.rect.width) * int(roi.rect.height)
            for roi in target.rois
            if roi.type == "hand"
        ]
        return max(areas, default=0)

    def _select_gesture(self, msg):
        supported = {
            GESTURE_THUMB_UP,
            GESTURE_MUTE,
            GESTURE_PALM,
            GESTURE_THUMB_LEFT,
            GESTURE_THUMB_RIGHT,
        }
        matches = []
        for target in msg.targets:
            area = self._hand_area(target)
            for attribute in target.attributes:
                if attribute.type != "gesture":
                    continue
                gesture = int(round(attribute.value))
                confidence = float(attribute.confidence)
                if (gesture in supported and
                        confidence >= self._min_confidence):
                    matches.append((area, confidence, gesture))
        if not matches:
            return None
        matches.sort(reverse=True)
        return matches[0][2]

    def _on_gestures(self, msg):
        self._last_message_at = time.monotonic()
        if self._user_active:
            self._publish_stop()
            return
        gesture = self._select_gesture(msg)
        if gesture is None or gesture == GESTURE_MUTE:
            self._last_gesture = None
            self._candidate = None
            self._candidate_frames = 0
            self._publish_stop()
            return

        self._last_valid_at = time.monotonic()
        self._last_gesture = gesture
        if gesture != self._candidate:
            self._candidate = gesture
            self._candidate_frames = 1
            self._publish_stop()
            return

        self._candidate_frames += 1
        if self._candidate_frames < self._hold_frames:
            return

        command = Twist()
        if gesture == GESTURE_THUMB_UP:
            command.linear.x = self._move_speed
        elif gesture == GESTURE_PALM:
            command.linear.x = -self._move_speed
        elif gesture == GESTURE_THUMB_LEFT:
            command.angular.z = -self._turn_speed
        elif gesture == GESTURE_THUMB_RIGHT:
            command.angular.z = self._turn_speed
        else:
            self._publish_stop()
            return

        if gesture != self._active_gesture:
            self.get_logger().info("Gesture command: %d" % gesture)
        self._active_gesture = gesture
        self._stopped = False
        self._publisher.publish(command)

    def _watchdog(self):
        if self._user_active:
            self._publish_stop()
            return
        if (not self._stopped and
                time.monotonic() - self._last_valid_at > self._lost_timeout):
            self._candidate = None
            self._candidate_frames = 0
            self._publish_stop()

    def _publish_stop(self):
        if self._stopped:
            return
        self._publisher.publish(Twist())
        self._active_gesture = None
        self._stopped = True

    def _publish_status(self):
        state = 'manual_paused' if self._user_active else (
            'active' if not self._stopped else 'ready')
        message = String()
        message.data = (
            '{"state":"%s","running":true,"lastGestureAt":%.3f,'
            '"lastMessageAt":%.3f,"lastGesture":%s,"candidateFrames":%d,'
            '"holdFrames":%d,"lostTimeout":%.2f,"commandActive":%s}' % (
                state,
                self._last_valid_at,
                self._last_message_at,
                'null' if self._last_gesture is None else str(self._last_gesture),
                self._candidate_frames,
                self._hold_frames,
                self._lost_timeout,
                'true' if not self._stopped else 'false'))
        self._status_pub.publish(message)

    def destroy_node(self):
        self._stopped = False
        self._publish_stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GestureRemapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
