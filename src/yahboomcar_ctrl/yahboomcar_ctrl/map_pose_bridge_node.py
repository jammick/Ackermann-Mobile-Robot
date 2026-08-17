#!/usr/bin/env python3
"""Publish the robot pose and map-to-odom transform from the live TF tree."""

import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class MapPoseBridge(Node):
    def __init__(self):
        super().__init__('map_pose_bridge')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_rate', 10.0)

        self._map_frame = self.get_parameter('map_frame').value
        self._odom_frame = self.get_parameter('odom_frame').value
        self._base_frame = self.get_parameter('base_frame').value
        rate = max(1.0, float(self.get_parameter('publish_rate').value))

        self._buffer = Buffer(cache_time=Duration(seconds=5.0))
        self._listener = TransformListener(self._buffer, self)
        self._pose_pub = self.create_publisher(PoseStamped, '/map_pose', 10)
        self._map_to_odom_pub = self.create_publisher(
            TransformStamped, '/map_to_odom', 10)
        self._last_warning = 0.0
        self._published_once = False
        self._timer = self.create_timer(1.0 / rate, self._publish_transforms)

    def _publish_transforms(self):
        try:
            base_tf = self._buffer.lookup_transform(
                self._map_frame, self._base_frame, Time())
            map_to_odom = self._buffer.lookup_transform(
                self._map_frame, self._odom_frame, Time())
        except TransformException as exc:
            now = time.monotonic()
            if now - self._last_warning >= 5.0:
                self.get_logger().warn(f'Map pose unavailable: {exc}')
                self._last_warning = now
            return

        pose = PoseStamped()
        pose.header = base_tf.header
        pose.pose.position.x = base_tf.transform.translation.x
        pose.pose.position.y = base_tf.transform.translation.y
        pose.pose.position.z = base_tf.transform.translation.z
        pose.pose.orientation = base_tf.transform.rotation
        self._pose_pub.publish(pose)
        self._map_to_odom_pub.publish(map_to_odom)
        if not self._published_once:
            self.get_logger().info('Publishing map-frame robot pose')
            self._published_once = True


def main(args=None):
    rclpy.init(args=args)
    node = MapPoseBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
