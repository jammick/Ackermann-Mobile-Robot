"""Start Astra camera and the on-demand exhibition recognizer."""

import os

from launch import LaunchDescription
from launch_ros.actions import Node


OCR_ENV = {
    'PYTHONPATH': '/home/sunrise/.r3plus_ocr_venv/lib/python3.10/site-packages:' +
                  os.environ.get('PYTHONPATH', ''),
    'PADDLE_PDX_CACHE_HOME': '/home/sunrise/ros_car/models/paddleocr',
    'PADDLE_PDX_MODEL_SOURCE': 'MODEL_SCOPE',
    'OMP_NUM_THREADS': '2',
    'OPENBLAS_NUM_THREADS': '2',
}


def generate_launch_description():
    camera = Node(
        package='astra_camera', executable='astra_camera_node', name='camera',
        namespace='camera', output='screen', parameters=[{
            'camera_name': 'camera', 'color_width': 320, 'color_height': 240,
            'color_fps': 15, 'enable_color': True, 'enable_depth': False,
            'enable_point_cloud': False, 'enable_colored_point_cloud': False,
            'publish_tf': False, 'tf_publish_rate': 0.0,
            'connection_delay': 100,
            'use_uvc_camera': True,
            'uvc_vendor_id': 0x2bc5,
            'uvc_product_id': 0x0501,
            'uvc_camera_format': 'mjpeg',
            'uvc_retry_count': 100,
        }])
    recognizer = Node(package='yahboomcar_ctrl', executable='exhibit_vision',
                      name='exhibit_vision', output='screen', additional_env=OCR_ENV)
    return LaunchDescription([camera, recognizer])
