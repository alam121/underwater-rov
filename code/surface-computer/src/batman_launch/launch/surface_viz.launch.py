import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Include viz.launch.py for RViz
    viz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("batman_launch"), "launch", "viz.launch.py")
        )
    )

    # Include core.launch.py for joy_node
    core = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("batman_launch"), "launch", "core.launch.py")
        )
    )

    # Include matplotlib_plots.launch.py for plotting
    matplotlib_plots = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("batman_launch"), "launch", "matplotlib_plots.launch.py")
        )
    )

    return LaunchDescription([viz, core, matplotlib_plots])