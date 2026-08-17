#!/usr/bin/env python3
"""Publish a bounded-rate camera stream for the DosoD + ReID follow pipeline."""

import threading

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class FollowImageGate(Node):
    """Keep ReID synchronized with detection without accumulating camera frames."""

    def __init__(self):
        super().__init__('follow_image_gate')
        self.declare_parameter('input_topic', '/camera/color/image_raw')
        self.declare_parameter('output_topic', '/follow/color/image_raw')
        self.declare_parameter('rate_hz', 6.0)
        self.declare_parameter('output_width', 0)
        self.declare_parameter('output_height', 0)

        camera_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        # Astra is a sensor-data publisher, while the D-Robotics DosoD and
        # ReID nodes request RELIABLE image delivery.  Keep those contracts
        # separate: one QoS profile cannot satisfy both sides.
        bpu_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._lock = threading.Lock()
        self._bridge = CvBridge()
        self._latest = None
        self._image_generation = 0
        self._published_generation = -1
        self._publisher = self.create_publisher(
            Image, self.get_parameter('output_topic').value, bpu_qos)
        self.create_subscription(
            Image, self.get_parameter('input_topic').value, self._on_image, camera_qos)
        rate = max(1.0, float(self.get_parameter('rate_hz').value))
        self.create_timer(1.0 / rate, self._publish_latest)

    def _on_image(self, message):
        with self._lock:
            self._latest = message
            self._image_generation += 1

    def _publish_latest(self):
        with self._lock:
            message = self._latest
            generation = self._image_generation
            if message is None or generation == self._published_generation:
                return
            self._published_generation = generation
        output = self._resize_for_bpu(message)
        if output is not None:
            self._publisher.publish(output)

    def _resize_for_bpu(self, message):
        width = int(self.get_parameter('output_width').value)
        height = int(self.get_parameter('output_height').value)
        if width <= 0 or height <= 0 or (message.width == width and message.height == height):
            return message
        try:
            image = self._bridge.imgmsg_to_cv2(message, desired_encoding=message.encoding)
            resized = cv2.resize(image, (width, height), interpolation=cv2.INTER_LINEAR)
            output = self._bridge.cv2_to_imgmsg(resized, encoding=message.encoding)
            output.header = message.header
            return output
        except Exception as exc:
            self.get_logger().warn('Follow image resize failed: %s' % exc)
            return None


def main(args=None):
    rclpy.init(args=args)
    node = FollowImageGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
