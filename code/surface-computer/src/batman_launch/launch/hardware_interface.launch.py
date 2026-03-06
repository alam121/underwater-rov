import pathlib

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    launchdesc = LaunchDescription([
        DeclareLaunchArgument('teensy41', default_value='true'),
        DeclareLaunchArgument('servoTrim1', default_value='0.0'),
        DeclareLaunchArgument('servoTrim2', default_value='0.0'),
        DeclareLaunchArgument('servoTrim3', default_value='0.0'),
        DeclareLaunchArgument('servoTrim4', default_value='0.0'),
        DeclareLaunchArgument('direct_joystick_mode', default_value='true'),
    ])

    launchdesc.add_action(Node(
        package='batman_interface',
        executable='batman_interface_node',
        name='batman_interface',
        parameters=[{
            'direct_joystick_mode': LaunchConfiguration('direct_joystick_mode'),
            'servoTrim1': LaunchConfiguration('servoTrim1'),
            'servoTrim2': LaunchConfiguration('servoTrim2'),
            'servoTrim3': LaunchConfiguration('servoTrim3'),
            'servoTrim4': LaunchConfiguration('servoTrim4'),
        }],
        output='screen',
        condition=IfCondition(LaunchConfiguration('teensy41'))
    ))

    return launchdesc
