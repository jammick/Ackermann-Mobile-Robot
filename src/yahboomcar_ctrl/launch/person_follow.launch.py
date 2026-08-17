"""
person_follow.launch.py — 人体跟随模式启动文件

架构:
  r3plus_bringup → 底盘驱动 (订阅 /cmd_vel, 发布 /odom /battery /imu)
  Astra RGB-D → follow_image_gate → codec → mono2d_body_detection → person_follower → /cmd_vel

不启动 nav2 (与导航互斥)

关键: BPU 人体检测运行在 tros 环境下，自动加载 shm_fastdds.xml 改变 QoS。
      所有需要与 dosod 通信的节点必须使用相同的 FastDDS 配置，否则无法互通。
      因此全局设置 FASTRTPS_DEFAULT_PROFILES_FILE 和 RMW_FASTRTPS_USE_QOS_FROM_XML。
      astra_camera 是 C++ 节点，不受 FastDDS XML 影响（OpenNI 驱动走 USB，不走 DDS）。
"""

import os

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_yahboom = get_package_share_directory('yahboomcar_ctrl')
    pkg_hobot_shm = get_package_share_directory('hobot_shm')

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
    hobot_shm_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_hobot_shm, 'launch', 'hobot_shm.launch.py')
        )
    )

    # ---- 0. 底盘驱动 ----
    r3plus_bringup_dir = get_package_share_directory('r3plus_bringup')
    r3plus_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(r3plus_bringup_dir, 'launch', 'bringup.launch.py')
        ),
        launch_arguments={'use_rviz': 'false'}.items()
    )

    ydlidar = Node(
        package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node', output='screen', emulate_tty=True,
        parameters=[os.path.join(
            get_package_share_directory('ydlidar_ros2_driver'), 'params', 'X3_pro.yaml')],
    )

    # ---- Astra 相机 (RGB 320x240 + Depth 320x240) ----
    camera_params = {
        'camera_name': 'camera',
        'depth_registration': True,
        'enable_point_cloud': False,
        'enable_colored_point_cloud': False,
        'connection_delay': 100,
        'color_width': 320,
        'color_height': 240,
        'color_fps': 15,
        'enable_color': True,
        'depth_width': 320,
        'depth_height': 240,
        'depth_fps': 30,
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

    # The body detector consumes the bounded-rate NV12 stream produced above.
    follow_image_gate = Node(
        package='yahboomcar_ctrl', executable='follow_image_gate',
        name='follow_image_gate', output='screen', parameters=[{
            'input_topic': '/camera/color/image_raw',
            'output_topic': '/follow/color/image_raw',
            'rate_hz': 10.0,
            'output_width': 960,
            'output_height': 544,
        }],
    )
    # Convert the throttled RGB stream to the detector's shared-memory NV12 input.
    rgb_to_jpeg = Node(
        package='hobot_codec', executable='hobot_codec_republish',
        name='follow_rgb_to_jpeg', output='screen', parameters=[{
            'channel': 0, 'in_mode': 'ros', 'in_format': 'rgb8',
            'out_mode': 'ros', 'out_format': 'jpeg',
            'sub_topic': '/follow/color/image_raw',
            'pub_topic': '/follow/color/jpeg',
            'input_framerate': 10, 'output_framerate': 10,
        }])
    jpeg_to_nv12 = Node(
        package='hobot_codec', executable='hobot_codec_republish',
        name='follow_jpeg_to_nv12', output='screen', parameters=[{
            'channel': 1, 'in_mode': 'ros', 'in_format': 'jpeg',
            'out_mode': 'shared_mem', 'out_format': 'nv12',
            'sub_topic': '/follow/color/jpeg',
            'pub_topic': '/hbmem_img',
            'input_framerate': 10, 'output_framerate': 10,
        }])

    # ---- mono2d body detector ----
    body_detector_node = Node(
        package='mono2d_body_detection',
        executable='mono2d_body_detection',
        name='follow_body_detector',
        output='screen',
        parameters=[{
            'model_file_name':
                '/opt/tros/humble/lib/mono2d_body_detection/config/'
                'multitask_body_head_face_hand_kps_960x544.hbm',
            'model_type': 0,
            'ai_msg_pub_topic_name': '/perception/detection/follow_body',
        }],
        arguments=['--ros-args', '--log-level', 'warn'],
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
        parameters=[follow_params, {
            'detection_topic': '/perception/detection/follow_body',
        }],
    )

    # OCR shares the Astra RGB stream and warms while following binds/tracks.
    # A visitor can then ask about the exhibit without switching visual modes.
    exhibit_vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_yahboom, 'launch', 'exhibit_vision_overlay.launch.py')
        )
    )

    return LaunchDescription([
        set_ld_path,
        set_fastrtps_xml,
        set_qos_from_xml,
        hobot_shm_launch,
        r3plus_launch,
        ydlidar,
        camera_node,
        follow_image_gate,
        rgb_to_jpeg,
        jpeg_to_nv12,
        body_detector_node,
        follower_node,
        exhibit_vision,
    ])
