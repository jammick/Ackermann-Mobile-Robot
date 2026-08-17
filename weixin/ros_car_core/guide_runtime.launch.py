#!/usr/bin/env python3
"""Shared TTS and exhibition guide runtime."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    tts_key = DeclareLaunchArgument(
        "tts_api_key",
        default_value="bd865836-3f8e-4dfb-864d-41ba7ed875e6",
        description="Doubao TTS API key",
    )
    tts = Node(
        package="yahboomcar_ctrl",
        executable="tts_player",
        name="tts_player",
        output="screen",
        parameters=[{
            "tts_api_key": LaunchConfiguration("tts_api_key"),
            "tts_speaker": "zh_female_vv_uranus_bigtts",
            "tts_resource_id": "seed-tts-2.0",
            "tts_format": "pcm",
            "tts_speed": 0,
            "tts_volume": 0,
        }],
        respawn=True,
        respawn_delay=2.0,
    )
    guide = Node(
        package="yahboomcar_ctrl",
        executable="tour_guide",
        name="tour_guide",
        output="screen",
        parameters=[{
            "navigation_timeout": 180.0,
            "advance_delay": 1.0,
            "arrival_distance": 0.18,
        }],
        respawn=True,
        respawn_delay=2.0,
    )
    return LaunchDescription([tts_key, tts, guide])
