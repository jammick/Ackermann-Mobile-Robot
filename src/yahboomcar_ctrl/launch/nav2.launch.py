#!/usr/bin/python3

import os
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    pkg_yahboom = get_package_share_directory('yahboomcar_ctrl')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # 展开 ~ 和相对路径
    map_file = os.path.expanduser(
        LaunchConfiguration('map').perform(context))
    localization_engine = LaunchConfiguration(
        'localization_engine', default='amcl').perform(context).strip().lower()
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    autostart = LaunchConfiguration('autostart', default='true')

    nav2_params_template = os.path.join(pkg_yahboom, 'config', 'nav2_params.yaml')

    # Dynamically resolve BT XML paths (avoid hardcoded absolute paths)
    bt_nav_to_pose = os.path.join(
        pkg_yahboom, 'behavior_trees',
        'navigate_to_pose_w_replanning_and_recovery_ackermann.xml')
    bt_nav_through_poses = os.path.join(
        pkg_yahboom, 'behavior_trees',
        'navigate_through_poses_w_replanning_and_recovery_ackermann.xml')

    # Read params, replace hardcoded BT paths with resolved paths
    with open(nav2_params_template, 'r') as f:
        params_text = f.read()
    params_text = params_text.replace(
        '/home/sunrise/ros_car/src/yahboomcar_ctrl/behavior_trees/'
        'navigate_to_pose_w_replanning_and_recovery_ackermann.xml',
        bt_nav_to_pose)
    params_text = params_text.replace(
        '/home/sunrise/ros_car/src/yahboomcar_ctrl/behavior_trees/'
        'navigate_through_poses_w_replanning_and_recovery_ackermann.xml',
        bt_nav_through_poses)

    # Write to temp file so Nav2 can read it
    nav2_params_file = os.path.join(
        tempfile.gettempdir(), 'nav2_params_resolved.yaml')
    with open(nav2_params_file, 'w') as f:
        f.write(params_text)

    # Legacy maps still use Nav2's map_server + AMCL. New pose-graph maps
    # already provide /map and map->odom through localization_slam_toolbox.
    localization_launch = None
    if localization_engine == 'amcl':
        localization_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_dir, 'launch', 'localization_launch.py')
            ),
            launch_arguments={
                'map': map_file,
                'use_sim_time': use_sim_time,
                'params_file': nav2_params_file,
                'autostart': autostart,
            }.items(),
        )

    # Navigation: planner + controller + behaviors + bt_navigator
    # Uses CUSTOM navigation launch (no velocity_smoother) so that WallEscape
    # can publish reverse commands directly to /cmd_vel without conflict.
    # velocity_smoother continuously publishes to /cmd_vel even when idle (0),
    # which overrides WallEscape's reverse commands and prevents escape.
    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_yahboom, 'launch', 'navigation_launch_custom.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_file,
            'autostart': autostart,
        }.items(),
    )

    # WallEscape recovery server (BackUp action for behavior tree)
    # Must be started alongside Nav2 so BT can call <BackUp> nodes.
    wall_escape_node = Node(
        package='yahboomcar_ctrl',
        executable='wall_escape_server',
        name='wall_escape_server',
        output='screen',
        parameters=[{
            'scan_topic': '/scan',
            'cmd_vel_topic': '/cmd_vel_escape',
            'front_clear_dist': 0.50,
            'front_danger_dist': 0.25,
            'rear_start_clearance': 0.30,
            'rear_stop_dist': 0.16,
            'rev_speed': 0.18,
            'fwd_speed': 0.18,
            'max_reverse_time': 7.0,
            'max_reverse_distance': 1.20,
            'long_reverse_step': 0.25,
            'max_total_time': 30.0,
        }]
    )

    return [
        *([localization_launch] if localization_launch else []),
        nav2_bringup_launch,
        wall_escape_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(
            os.path.expanduser('~'), 'ros_car', 'maps', 'my_map.yaml')),
        DeclareLaunchArgument('localization_engine', default_value='amcl',
                              description='amcl or slam_toolbox'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
