#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    
    # Launch configuration variables
    enable_matplotlib = LaunchConfiguration('enable_matplotlib')
    
    # Declare launch arguments
    declare_enable_matplotlib_cmd = DeclareLaunchArgument(
        name='enable_matplotlib',
        default_value='True',
        description='Whether to start the matplotlib plotter'
    )
    
    # Get the package share directory and construct script path
    package_share_dir = get_package_share_directory('batman_launch')
    script_path = os.path.join(package_share_dir, 'scripts', 'matplotlib_plotter.py')
    
    # Matplotlib plotter node
    matplotlib_plotter_node = Node(
        executable='python3',
        name='rov_matplotlib_plotter',
        arguments=[script_path],
        output='screen',
        condition=IfCondition(enable_matplotlib),
        parameters=[{
            'use_sim_time': False
        }]
    )
    
    # Create the launch description
    ld = LaunchDescription()
    
    # Add launch arguments
    ld.add_action(declare_enable_matplotlib_cmd)
    
    # Add nodes
    ld.add_action(matplotlib_plotter_node)
    
    return ld
