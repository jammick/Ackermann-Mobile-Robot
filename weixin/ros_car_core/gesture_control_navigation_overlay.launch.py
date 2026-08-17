"""Gesture pipeline reusing navigation's camera, NV12 image and body detector."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    tros_lib = '/opt/tros/humble/lib'
    return LaunchDescription([
        Node(
            package='hand_lmk_detection', executable='hand_lmk_detection',
            name='hand_lmk_detection', output='screen', parameters=[{
                'model_file_name': tros_lib + '/hand_lmk_detection/config/handLMKs.hbm',
                'ai_msg_pub_topic_name': '/hobot_hand_lmk_detection',
                'ai_msg_sub_topic_name': '/perception/detection/navigation_body',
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
                'move_speed': 0.18,
                'turn_speed': 0.55,
                'hold_frames': 1,
                'lost_timeout': 0.8,
                'min_confidence': 0.0,
            }]),
    ])
