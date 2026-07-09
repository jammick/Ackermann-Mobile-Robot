"""
gesture_control.launch.py — 手势控制模式

架构:
  r3plus_bringup → 底盘驱动
  Astra 相机 (RGB 640x480, 使用 astra_camera 替代 hobot_usb_cam)
    → hobot_codec (JPEG→NV12, ROS topic 输入)
    → mono2d_body_detection (人体+手部检测, BPU)
    → hand_lmk_detection (手部21关键点, BPU)
    → hand_gesture_detection (手势分类)
    → gesture_control (手势→cmd_vel)

支持手势:
  Okay (唤醒) → 激活控制
  Awesome/666 → 前进
  Victory/Yeah → 后退
  ThumbRight  → 右转
  ThumbLeft   → 左转
  Palm (重置) → 停车

与导航/跟随模式互斥

注意: 使用 astra_camera 替代 hobot_usb_cam，因为 RDK X5 平台上
      Astra UVC 设备通过 astra_camera OpenNI 驱动访问，
      hobot_usb_cam 需要标准 /dev/videoX 设备在此平台上不可用。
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

    # ---- 全局环境: 统一 FastDDS 配置 (与 tros 节点通信必须) ----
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

    # ---- 0. 底盘驱动 ----
    # 手势模式自带底盘驱动。与voice模式互斥(r3plus_manager自动停止voice)，
    # voice停止后释放串口，gesture的驱动接管。
    r3plus_bringup_dir = get_package_share_directory('r3plus_bringup')
    r3plus_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(r3plus_bringup_dir, 'launch', 'bringup.launch.py')
        ),
        launch_arguments={'use_rviz': 'false'}.items()
    )

    # ---- 1. Astra 相机 (RGB 640x480, 替代 hobot_usb_cam) ----
    # 注意: Astra Pro UVC 不支持 960x544, 使用 640x480 (MJPEG 30fps)
    # mono2d 模型 (960x544.hbm) 可处理不同分辨率输入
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
    # astra_camera 发布 /camera/color/image_raw (sensor_msgs/Image, rgb8)
    # hobot_codec 只支持 CompressedImage 输入, 需要桥接节点转换
    # 使用 cv_bridge + OpenCV JPEG 编码，比 image_transport republish 更可靠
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
    # hobot_codec 从 ROS topic 订阅 CompressedImage 并转为共享内存 NV12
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
            {'time_interval_sec': 0.25},
        ],
        arguments=['--ros-args', '--log-level', 'error'],
    )

    # ---- 7. 手势控制 → cmd_vel ----
    # 参数恢复为与原始 Yahboom 一致，只做适度优化
    gesture_ctrl_node = Node(
        package='gesture_control',
        executable='gesture_control',
        output='screen',
        parameters=[
            {'ai_msg_sub_topic_name': '/hobot_hand_gesture_detection'},
            {'twist_pub_topic_name': '/cmd_vel'},
            {'activate_wakeup_gesture': 0},       # 0=无需Okay唤醒，直接响应所有手势(与原始一致)
            {'track_serial_lost_num_thr': 100},   # 原始值100，适中
            {'move_step': 0.5},                   # 原始值0.5
            {'rotate_step': 0.5},                 # 原始值0.5
        ],
        arguments=['--ros-args', '--log-level', 'warn'],
    )

    return LaunchDescription([
        # 环境
        set_ld_path,
        set_fastrtps_xml,
        set_qos_from_xml,
        # 底盘驱动 (voice互斥, 接管串口)
        r3plus_launch,
        # 手势管线 (astra_camera → image_to_compressed → hobot_codec → mono2d → hand_lmk → hand_gesture → gesture_control)
        camera_node,
        shm_node,
        img_to_compressed_node,
        nv12_codec_node,
        mono2d_node,
        hand_lmk_node,
        hand_gesture_node,
        gesture_ctrl_node,
    ])
