"""
gesture_control_nodriver.launch.py — 手势控制（无底盘驱动版）

与 voice_control.launch.py 配合使用，底盘驱动由 voice_control 提供。
只启动：摄像头 + 共享内存 + 图像桥 + 编解码 + 人体检测 + 手部关键点 + 手势识别 + gesture_remap
"""

import os

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    tros_lib = '/opt/tros/humble/lib'

    # ---- 全局环境: 统一 FastDDS 配置 ----
    current_ld = os.environ.get('LD_LIBRARY_PATH', '')
    if tros_lib not in current_ld:
        new_ld = f'{tros_lib}:{current_ld}'
    else:
        new_ld = current_ld

    shm_xml = f'{tros_lib}/hobot_shm/config/shm_fastdds.xml'

    set_ld_path = SetEnvironmentVariable(name='LD_LIBRARY_PATH', value=new_ld)
    set_fastrtps_xml = SetEnvironmentVariable(
        name='FASTRTPS_DEFAULT_PROFILES_FILE', value=shm_xml
    )
    set_qos_from_xml = SetEnvironmentVariable(
        name='RMW_FASTRTPS_USE_QOS_FROM_XML', value='1'
    )

    # ---- 1. Astra 相机 (RGB 640x480) ----
    camera_params = {
        'camera_name': 'camera',
        'depth_registration': False,
        'enable_point_cloud': False,
        'enable_colored_point_cloud': False,
        'connection_delay': 100,
        'color_width': 640,
        'color_height': 480,
        'color_fps': 30,
        'enable_color': True,
        'depth_width': 320,
        'depth_height': 240,
        'depth_fps': 15,
        'enable_depth': False,
        'ir_width': 320,
        'ir_height': 240,
        'ir_fps': 15,
        'enable_ir': False,
        'publish_tf': False,
        'tf_publish_rate': 0.0,
        'use_uvc_camera': True,
        'uvc_vendor_id': 0x2bc5,
        'uvc_product_id': 0x0501,
        'uvc_camera_format': 'mjpeg',
        'uvc_retry_count': 100,
    }
    camera_node = Node(
        package='astra_camera',
        executable='astra_camera_node',
        name='camera',
        namespace='camera',
        output='screen',
        parameters=[camera_params],
    )

    # ---- 2. 零拷贝环境 ----
    shm_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('hobot_shm'),
                'launch', 'hobot_shm.launch.py'))
    )

    # ---- 2b. Image → CompressedImage 转换 ----
    img_to_compressed_node = Node(
        package='yahboomcar_ctrl',
        executable='image_to_compressed',
        name='img_to_compressed',
        output='log',
        parameters=[
            {'sub_topic': '/camera/color/image_raw'},
            {'pub_topic': '/camera/color/image_raw/compressed'},
            {'jpeg_quality': 90},
        ],
    )

    # ---- 3. 图像编码: CompressedImage → NV12 共享内存 ----
    nv12_codec_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('hobot_codec'),
                'launch', 'hobot_codec_decode.launch.py')),
        launch_arguments={
            'codec_in_mode': 'ros',
            'codec_in_format': 'jpeg',
            'codec_out_mode': 'shared_mem',
            'codec_sub_topic': '/camera/color/image_raw/compressed',
            'codec_pub_topic': '/hbmem_img',
        }.items()
    )

    # ---- 4. 人体+手部检测 (mono2d, BPU) ----
    mono2d_model = f'{tros_lib}/mono2d_body_detection/config/multitask_body_head_face_hand_kps_960x544.hbm'

    mono2d_node = Node(
        package='mono2d_body_detection',
        executable='mono2d_body_detection',
        output='screen',
        parameters=[
            {'model_file_name': mono2d_model},
            {'model_type': 0},
            {'ai_msg_pub_topic_name': '/hobot_mono2d_body_detection'},
        ],
        arguments=['--ros-args', '--log-level', 'error'],
    )

    # ---- 5. 手部关键点检测 (hand_lmk, BPU) ----
    hand_lmk_model = f'{tros_lib}/hand_lmk_detection/config/handLMKs.hbm'

    hand_lmk_node = Node(
        package='hand_lmk_detection',
        executable='hand_lmk_detection',
        output='screen',
        parameters=[
            {'model_file_name': hand_lmk_model},
            {'ai_msg_pub_topic_name': '/hobot_hand_lmk_detection'},
            {'ai_msg_sub_topic_name': '/hobot_mono2d_body_detection'},
        ],
        arguments=['--ros-args', '--log-level', 'error'],
    )

    # ---- 6. 手势识别 ----
    hand_gesture_node = Node(
        package='hand_gesture_detection',
        executable='hand_gesture_detection',
        output='screen',
        parameters=[
            {'ai_msg_pub_topic_name': '/hobot_hand_gesture_detection'},
            {'ai_msg_sub_topic_name': '/hobot_hand_lmk_detection'},
            {'is_dynamic_gesture': False},
            {'time_interval_sec': 0.10},
        ],
        arguments=['--ros-args', '--log-level', 'error'],
    )

    # ---- 7. 手势控制 → cmd_vel ----
    gesture_ctrl_node = Node(
        package='yahboomcar_ctrl',
        executable='gesture_remap',
        name='gesture_remap',
        output='screen',
        parameters=[
            {'input_topic': '/hobot_hand_gesture_detection'},
            {'output_topic': '/cmd_vel_gesture'},
            {'move_speed': 0.5},
            {'turn_speed': 0.5},
            {'hold_frames': 2},
            {'lost_timeout': 0.6},
            {'min_confidence': 0.0},
        ],
        arguments=['--ros-args', '--log-level', 'warn'],
    )

    return LaunchDescription([
        set_ld_path,
        set_fastrtps_xml,
        set_qos_from_xml,
        camera_node,
        shm_node,
        img_to_compressed_node,
        nv12_codec_node,
        mono2d_node,
        hand_lmk_node,
        hand_gesture_node,
        gesture_ctrl_node,
    ])
