"""Standalone laser-only person follow with base, motion arbiter and lidar."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('r3plus_bringup')
    lidar = get_package_share_directory('ydlidar_ros2_driver')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', 'bringup.launch.py')),
            launch_arguments={'use_rviz': 'false'}.items()),
        Node(package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
             name='ydlidar_ros2_driver_node', output='screen', emulate_tty=True,
             parameters=[os.path.join(lidar, 'params', 'X3_pro.yaml')]),
        Node(package='yahboomcar_ctrl', executable='lidar_person_follower',
             name='lidar_person_follower', output='screen'),
    ])
