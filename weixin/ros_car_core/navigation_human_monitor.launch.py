#!/usr/bin/env python3
"""Low-rate body detection used only to classify Nav2 path blockage."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    tros_lib = '/opt/tros/humble/lib'
    ld_path = os.environ.get('LD_LIBRARY_PATH', '')
    if tros_lib not in ld_path:
        ld_path = tros_lib + ':' + ld_path
    shm = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('hobot_shm'), 'launch', 'hobot_shm.launch.py')))
    # Keep OCR warm on navigation's already-running Astra stream. This is a
    # CPU-only consumer and does not create a second camera or BPU detector.
    exhibit_vision = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('yahboomcar_ctrl'), 'launch',
        'exhibit_vision_overlay.launch.py')))
    return LaunchDescription([
        SetEnvironmentVariable(name='LD_LIBRARY_PATH', value=ld_path),
        SetEnvironmentVariable(
            name='FASTRTPS_DEFAULT_PROFILES_FILE',
            value=tros_lib + '/hobot_shm/config/shm_fastdds.xml'),
        SetEnvironmentVariable(name='RMW_FASTRTPS_USE_QOS_FROM_XML', value='1'),
        shm,
        Node(
            package='yahboomcar_ctrl', executable='follow_image_gate',
            name='navigation_image_gate', output='log', parameters=[{
                'input_topic': '/camera/color/image_raw',
                'output_topic': '/navigation/color/image_raw',
                # This stream is shared by human courtesy detection and the
                # navigation gesture overlay.  Three FPS made gesture control
                # inherently laggy before hand inference even began.
                'rate_hz': 6.0, 'output_width': 960, 'output_height': 544,
            }]),
        Node(
            package='hobot_codec', executable='hobot_codec_republish',
            name='navigation_rgb_to_jpeg', output='log', parameters=[{
                'channel': 0, 'in_mode': 'ros', 'in_format': 'rgb8',
                'out_mode': 'ros', 'out_format': 'jpeg',
                'sub_topic': '/navigation/color/image_raw',
                'pub_topic': '/navigation/color/jpeg',
                'input_framerate': 6, 'output_framerate': 6,
            }]),
        Node(
            package='hobot_codec', executable='hobot_codec_republish',
            name='navigation_jpeg_to_nv12', output='log', parameters=[{
                'channel': 1, 'in_mode': 'ros', 'in_format': 'jpeg',
                'out_mode': 'shared_mem', 'out_format': 'nv12',
                'sub_topic': '/navigation/color/jpeg',
                # Installed mono2d_body_detection reads the fixed shared
                # memory input /hbmem_img; its old input-topic parameter is
                # ignored by this runtime.
                'pub_topic': '/hbmem_img',
                'input_framerate': 6, 'output_framerate': 6,
            }]),
        Node(
            package='mono2d_body_detection', executable='mono2d_body_detection',
            name='navigation_body_detector', output='log', parameters=[{
                'model_file_name': tros_lib +
                    '/mono2d_body_detection/config/multitask_body_head_face_hand_kps_960x544.hbm',
                'model_type': 0,
                'ai_msg_pub_topic_name': '/perception/detection/navigation_body',
            }], arguments=['--ros-args', '--log-level', 'error']),
        Node(
            package='yahboomcar_ctrl', executable='navigation_human_monitor',
            name='navigation_human_monitor', output='screen'),
        exhibit_vision,
    ])
