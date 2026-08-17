"""Laser-only person follow when the base/lidar are already running."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='yahboomcar_ctrl', executable='lidar_person_follower',
             name='lidar_person_follower', output='screen'),
    ])
