"""Run gesture recognition on top of an existing camera/base stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    tros_lib = '/opt/tros/humble/lib'
    package = get_package_share_directory('yahboomcar_ctrl')
    ld_path = os.environ.get('LD_LIBRARY_PATH', '')
    if tros_lib not in ld_path:
        ld_path = tros_lib + ':' + ld_path

    codec = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('hobot_codec'),
            'launch', 'hobot_codec_decode.launch.py')),
        launch_arguments={
            'codec_in_mode': 'ros',
            'codec_in_format': 'jpeg',
            'codec_out_mode': 'shared_mem',
            'codec_sub_topic': '/camera/color/image_raw/compressed',
            'codec_pub_topic': '/hbmem_img',
        }.items())
    shared_memory = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('hobot_shm'), 'launch', 'hobot_shm.launch.py')))

    return LaunchDescription([
        SetEnvironmentVariable(name='LD_LIBRARY_PATH', value=ld_path),
        SetEnvironmentVariable(
            name='FASTRTPS_DEFAULT_PROFILES_FILE',
            value=tros_lib + '/hobot_shm/config/shm_fastdds.xml'),
        SetEnvironmentVariable(name='RMW_FASTRTPS_USE_QOS_FROM_XML', value='1'),
        shared_memory,
        Node(
            package='yahboomcar_ctrl', executable='image_to_compressed',
            name='image_to_compressed', output='log', parameters=[{
                'sub_topic': '/camera/color/image_raw',
                'pub_topic': '/camera/color/image_raw/compressed',
                'jpeg_quality': 90,
            }]),
        codec,
        Node(
            package='mono2d_body_detection', executable='mono2d_body_detection',
            name='mono2d_body_detection', output='screen', parameters=[{
                'model_file_name': tros_lib +
                    '/mono2d_body_detection/config/multitask_body_head_face_hand_kps_960x544.hbm',
                'model_type': 0,
                'ai_msg_pub_topic_name': '/hobot_mono2d_body_detection',
            }], arguments=['--ros-args', '--log-level', 'error']),
        Node(
            package='hand_lmk_detection', executable='hand_lmk_detection',
            name='hand_lmk_detection', output='screen', parameters=[{
                'model_file_name': tros_lib + '/hand_lmk_detection/config/handLMKs.hbm',
                'ai_msg_pub_topic_name': '/hobot_hand_lmk_detection',
                'ai_msg_sub_topic_name': '/hobot_mono2d_body_detection',
            }], arguments=['--ros-args', '--log-level', 'error']),
        Node(
            package='hand_gesture_detection', executable='hand_gesture_detection',
            name='hand_gesture_detection', output='screen', parameters=[{
                'ai_msg_pub_topic_name': '/hobot_hand_gesture_detection',
                'ai_msg_sub_topic_name': '/hobot_hand_lmk_detection',
                'is_dynamic_gesture': False,
                'time_interval_sec': 0.10,
            }], arguments=['--ros-args', '--log-level', 'error']),
        Node(
            package='yahboomcar_ctrl', executable='gesture_remap',
            name='gesture_remap', output='screen', parameters=[{
                'input_topic': '/hobot_hand_gesture_detection',
                'output_topic': '/cmd_vel_gesture',
                'move_speed': 0.5,
                'turn_speed': 0.5,
                'hold_frames': 2,
                'lost_timeout': 0.6,
                'min_confidence': 0.0,
            }]),
    ])
