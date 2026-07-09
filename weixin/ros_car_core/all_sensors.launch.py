#!/usr/bin/python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, AndSubstitution, NotSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    pkg_r3plus = get_package_share_directory('r3plus_bringup')
    pkg_ydlidar = get_package_share_directory('ydlidar_ros2_driver')
    pkg_yahboom = get_package_share_directory('yahboomcar_ctrl')

    use_slam = LaunchConfiguration('use_slam', default='true')
    use_nav2 = LaunchConfiguration('use_nav2', default='false')
    # 展开 ~ 以避免 map_server 路径错误
    map_file = os.path.expanduser(
        LaunchConfiguration('map').perform(context))

    r3plus_params = os.path.join(pkg_r3plus, 'config', 'r3plus.yaml')
    r3plus_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_r3plus, 'launch', 'bringup.launch.py')
        ),
        launch_arguments={
            'params_file': r3plus_params,
            'use_rviz': 'false',
        }.items(),
    )

    ydlidar_params = os.path.join(pkg_ydlidar, 'params', 'X3_pro.yaml')
    ydlidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        emulate_tty=True,
        parameters=[ydlidar_params],
    )

    camera_params = {
        'camera_name': 'camera',
        'depth_registration': False,
        'enable_point_cloud': False,       # 不再需要点云，depthimage_to_laserscan 直接用深度图
        'enable_colored_point_cloud': False,
        'connection_delay': 100,
        'color_width': 320,                # 降低分辨率节省 CPU（RDK X5 A55 较弱）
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
        'enable_ir': False,                # 不用 IR，进一步节省资源
        'publish_tf': False,               # 关闭：camera TF与URDF/robot_state_publisher冲突
        'tf_publish_rate': 0.0,
    }
    camera_node = Node(
        package='astra_camera',
        executable='astra_camera_node',
        name='camera',
        namespace='camera',
        output='screen',
        parameters=[camera_params],
    )

    # depthimage_to_laserscan: 将深度图像中间行转换为虚拟 LaserScan
    # CPU 开销极低（逐行取像素，无 3D 处理），为 costmap 提供前方障碍物信息
    depth_to_laser_node = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depthimage_to_laserscan',
        output='screen',
        parameters=[{
            'scan_height': 10,              # 取深度图中间 10 行像素（增加鲁棒性）
            'range_min': 0.3,               # 最小距离 0.3m（过滤噪声和地面）
            'range_max': 3.0,               # 最大距离 3.0m（与 LiDAR obstacle_max_range 对齐）
            'scan_time': 0.067,             # ~15fps
            'output_frame': 'camera_link',  # 输出 frame（costmap 会自动转换到 odom/map）
        }],
        remappings=[
            ('depth', '/camera/depth/image_raw'),
            ('depth_camera_info', '/camera/depth/camera_info'),
            ('scan', '/depth_scan'),     # Remap output to /depth_scan to avoid conflict with LiDAR /scan
        ],
    )

    # slam_toolbox (ONLY when use_slam:=true AND use_nav2:=false)
    slam_params = os.path.join(pkg_yahboom, 'config', 'slam_toolbox_params.yaml')
    slam_node = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params],
        condition=IfCondition(
            AndSubstitution(
                LaunchConfiguration('use_slam'),
                NotSubstitution(LaunchConfiguration('use_nav2'))
            )
        ),
    )

    # Nav2 (ONLY when use_nav2:=true, overrides slam)
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_yahboom, 'launch', 'nav2.launch.py')
        ),
        condition=IfCondition(use_nav2),
        launch_arguments={
            'map': map_file,
            'use_sim_time': 'false',
        }.items(),
    )

    return [
        r3plus_launch,
        ydlidar_node,
        camera_node,
        depth_to_laser_node,
        slam_node,
        nav2_launch,
        # WallEscape: replaces nav2's stock /backup behavior with a
        # J-turn (reverse+steer → forward+opposite steer) to escape walls.
        Node(
            package='yahboomcar_ctrl',
            executable='wall_escape_server',
            name='wall_escape_server',
            output='screen',
            condition=IfCondition(use_nav2),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_slam', default_value='true',
                              description='Start slam_toolbox for mapping'),
        DeclareLaunchArgument('use_nav2', default_value='false',
                              description='Start Nav2 navigation (requires saved map)'),
        DeclareLaunchArgument('map', default_value=os.path.join(
            os.path.expanduser('~'), 'ros_car', 'maps', 'my_map.yaml'),
                              description='Path to saved map YAML file'),
        OpaqueFunction(function=launch_setup),
    ])
