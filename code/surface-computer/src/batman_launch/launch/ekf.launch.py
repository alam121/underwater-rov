import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare launch arguments
    ekf_enabled_arg = DeclareLaunchArgument(
        'ekf_enabled',
        default_value='true',
        description='Enable EKF state estimation'
    )

    # Get the path to the EKF configuration file
    config_dir = os.path.join(get_package_share_directory('batman_launch'), 'config')
    ekf_config_path = os.path.join(config_dir, 'ekf.yaml')

    # EKF Node
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path],
        condition=IfCondition(LaunchConfiguration('ekf_enabled'))
    )

    return LaunchDescription([
        ekf_enabled_arg,
        ekf_node
    ])