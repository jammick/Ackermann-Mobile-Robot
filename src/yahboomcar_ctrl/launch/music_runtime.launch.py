#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="yahboomcar_ctrl",
            executable="music_player",
            name="music_player",
            output="screen",
            parameters=[
                {"library_dir": "/home/sunrise/ros_car/media/music"},
                {"http_port": 8091},
                {"audio_device": "plughw:CARD=duplexaudio,DEV=0"},
            ],
        ),
    ])
