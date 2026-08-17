"""Start only recognition when navigation already owns the Astra camera."""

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
    return LaunchDescription([
        Node(package='yahboomcar_ctrl', executable='exhibit_vision',
             name='exhibit_vision', output='screen', additional_env=OCR_ENV)
    ])
