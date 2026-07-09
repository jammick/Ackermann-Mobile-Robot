#!/usr/bin/env python3
"""
image_to_compressed_node.py
订阅 sensor_msgs/Image, 发布 sensor_msgs/CompressedImage (JPEG)
用于 astra_camera (Image) → hobot_codec (CompressedImage) 的桥接
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge
import cv2


class ImageToCompressedNode(Node):
    def __init__(self):
        super().__init__('image_to_compressed')

        self.declare_parameter('sub_topic', '/camera/color/image_raw')
        self.declare_parameter('pub_topic', '/camera/color/image_raw/compressed')
        self.declare_parameter('jpeg_quality', 90)

        sub_topic = self.get_parameter('sub_topic').value
        pub_topic = self.get_parameter('pub_topic').value
        self._jpeg_quality = self.get_parameter('jpeg_quality').value

        self._bridge = CvBridge()
        self._encode_param = [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality]

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self._pub = self.create_publisher(CompressedImage, pub_topic, qos)
        self._sub = self.create_subscription(Image, sub_topic, self._on_image, qos)

        self.get_logger().info(
            f'Image→Compressed bridge: {sub_topic} → {pub_topic} (Q={self._jpeg_quality})'
        )

    def _on_image(self, msg):
        try:
            cv_img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'cv_bridge failed: {e}')
            return

        success, encoded = cv2.imencode('.jpg', cv_img, self._encode_param)
        if not success:
            self.get_logger().warn('JPEG encode failed')
            return

        out = CompressedImage()
        out.header = msg.header
        out.format = 'jpeg'
        out.data = encoded.tobytes()
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImageToCompressedNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
