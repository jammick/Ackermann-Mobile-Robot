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

    # Localization: map_server + amcl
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

    return [
        localization_launch,
        nav2_bringup_launch,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(
            os.path.expanduser('~'), 'ros_car', 'maps', 'my_map.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
