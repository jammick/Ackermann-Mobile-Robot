import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_r3plus = get_package_share_directory('r3plus_bringup')
    pkg_description = get_package_share_directory('yahboomcar_description')
    params_file_default = os.path.join(pkg_r3plus, 'config', 'r3plus.yaml')
    ekf_params_default = os.path.join(pkg_r3plus, 'config', 'ekf.yaml')

    # Load URDF
    urdf_file = os.path.join(pkg_description, 'urdf', 'r3plus.urdf')
    with open(urdf_file, 'r') as f:
        robot_description_content = f.read()

    # robot_state_publisher: publishes /robot_description and TF from URDF joints
    # This provides base_footprint->base_link and all other static transforms
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description_content}],
        output='screen',
    )

    # Driver node: publishes /odom, /imu, /vel_raw, /battery
    # Note: driver publishes odom->base_footprint TF at 50Hz (real-time, no delay)
    driver_node = Node(
        package='r3plus_bringup',
        executable='r3plus_driver',
        name='r3plus_driver',
        parameters=[LaunchConfiguration('params_file')],
        output='screen',
    )

    # Keep the motor driver single-writer even when navigation, follow,
    # gesture, voice and the miniprogram are all alive.
    motion_arbiter = Node(
        package='yahboomcar_ctrl',
        executable='motion_arbiter',
        name='motion_arbiter',
        output='screen',
    )

    # EKF node: fuses /odom + /imu → /odometry/filtered topic (for Nav2 closed-loop)
    # Note: EKF does NOT publish TF (publish_tf: false). Driver's TF is used instead.
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_params_default],
        output='screen',
    )

    ld = LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=params_file_default),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        robot_state_publisher,
        motion_arbiter,
        driver_node,
        ekf_node,
    ])

    return ld
