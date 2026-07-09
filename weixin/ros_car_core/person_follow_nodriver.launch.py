"""
person_follow_nodriver.launch.py — 人体跟随（无底盘驱动版）

与 voice_control.launch.py 配合使用，底盘驱动由 voice_control 提供。
只启动：摄像头 + 深度转激光 + 人体检测 + person_follower
"""

import os

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    pkg_yahboom = get_package_share_directory('yahboomcar_ctrl')

    # ---- 全局环境: 统一 FastDDS 配置 ----
    tros_lib = '/opt/tros/humble/lib'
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

    # ---- Astra 相机 (RGB 320x240 + Depth 320x240) ----
    camera_params = {
        'camera_name': 'camera',
        'depth_registration': False,
        'enable_point_cloud': False,
        'enable_colored_point_cloud': False,
        'connection_delay': 100,
        'color_width': 320,
        'color_height': 240,
        'color_fps': 15,
        'enable_color': True,
        'depth_width': 320,
        'depth_height': 240,
        'depth_fps': 15,
        'enable_depth': True,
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

    # ---- hobot_dosod (BPU 目标检测) ----
    dosod_config_dir = '/opt/tros/humble/lib/hobot_dosod/config'
    dosod_node = Node(
        package='hobot_dosod',
        executable='hobot_dosod',
        name='dosod',
        output='screen',
        parameters=[
            {'model_file_name': f'{dosod_config_dir}/dosod_mlp3x_l_rep-int8.bin'},
            {'vocabulary_file_name': f'{dosod_config_dir}/offline_vocabulary.json'},
            {'score_threshold': 0.2},
            {'feed_type': 1},
            {'is_shared_mem_sub': 0},
            {'ros_img_sub_topic_name': '/camera/color/image_raw'},
            {'msg_pub_topic_name': '/perception/detection/dosod'},
            {'trigger_mode': 0},
        ],
        arguments=['--ros-args', '--log-level', 'warn'],
    )

    # ---- 深度图转 LaserScan ----
    depth_to_scan = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depthimage_to_laserscan',
        output='screen',
        remappings=[
            ('depth', '/camera/depth/image_raw'),
            ('depth_camera_info', '/camera/depth/camera_info'),
            ('scan', '/depth_scan'),
        ],
        parameters=[
            {'scan_height': 10},
            {'scan_time': 0.033},
            {'range_min': 0.3},
            {'range_max': 3.0},
            {'output_frame': 'camera_link'},
            {'use_simulation': False},
        ],
    )

    # ---- 人体跟随节点 ----
    follow_params = os.path.join(
        pkg_yahboom, 'config', 'person_follow_params.yaml'
    )

    follower_node = Node(
        package='yahboomcar_ctrl',
        executable='person_follower',
        name='person_follower',
        output='screen',
        parameters=[follow_params],
    )

    return LaunchDescription([
        set_ld_path,
        set_fastrtps_xml,
        set_qos_from_xml,
        camera_node,
        depth_to_scan,
        dosod_node,
        follower_node,
    ])
