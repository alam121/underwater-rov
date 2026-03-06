import os
import launch

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    joystick = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("batman_launch"), "launch"),
                "/core.launch.py",
            ]
        )
    )

    # Add a launch argument to optionally include the blueboat mavlink
    # enabled by default so the BlueBoat launch starts without extra args
    blueboat_arg = DeclareLaunchArgument("blueboat", default_value="false")

    # Add a launch argument to optionally enable recording (default: false)
    record_arg = DeclareLaunchArgument("record", default_value="false")

    # Add a launch argument to optionally enable AI (default: false)
    ai_arg = DeclareLaunchArgument("ai", default_value="false")

    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("batman_launch"), "launch"),
                "/hardware_interface.launch.py",
            ]
        )
    )

    # EKF state estimation
    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("batman_launch"), "launch"),
                "/ekf.launch.py",
            ]
        )
    )

    # Use unified cameras.launch.py with different parameters for each camera
    camera1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("batman_launch"), "launch"),
                "/cameras.launch.py",
            ]
        ),
        launch_arguments={
            "camera_id": "1",
            "port": "5600",
            "jpeg_quality": "10",
        }.items(),
    )

    camera2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("batman_launch"), "launch"),
                "/cameras.launch.py",
            ]
        ),
        launch_arguments={
            "camera_id": "2",
            "port": "5601",
            "jpeg_quality": "10",
        }.items(),
    )

    camera3 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("batman_launch"), "launch"),
                "/cameras.launch.py",
            ]
        ),
        launch_arguments={
            "camera_id": "3",
            "port": "5602",
            "jpeg_quality": "10",
        }.items(),
    )

    camera4 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("batman_launch"), "launch"),
                "/cameras.launch.py",
            ]
        ),
        launch_arguments={
            "camera_id": "4",
            "port": "5603",
            "jpeg_quality": "10",
        }.items(),
    )

    # Jetson NVR for on-demand ROS bag recording
    nvr = Node(
        package="jetson_nvr",
        executable="nvr_manager",
        name="jetson_nvr_node",
        output="screen",
    )
    viz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("batman_launch"), "launch"),
                "/viz.launch.py",
            ]
        )
    )
    record = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("batman_launch"), "launch"),
                "/record.launch.py",
            ]
        ),
        condition=IfCondition(LaunchConfiguration("record")),
    )

    # DEPRECATED: passit launch is no longer needed
    # Joystick handling is now integrated directly into batman_interface_node
    # passit = IncludeLaunchDescription(
    #    PythonLaunchDescriptionSource([os.path.join(
    #       get_package_share_directory('batman_launch'), 'launch'),
    #       '/pass.launch.py'])
    # )

    ai_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("batman_launch"), "launch"),
                "/ai.launch.py",
            ]
        ),
        condition=IfCondition(LaunchConfiguration("ai")),
    )

    matplotlib_plots = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("batman_launch"), "launch"),
                "/matplotlib_plots.launch.py",
            ]
        )
    )

    # Include the blueboat package's launch only when requested
    blueboat = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(get_package_share_directory("batman_launch"), "launch"),
                "/blueboat.launch.py",
            ]
        ),
        condition=IfCondition(LaunchConfiguration("blueboat")),
    )

    return LaunchDescription(
        [
            blueboat_arg,
            record_arg,
            ai_arg,
            # joystick,
            hardware,
            # ekf,  # EKF state estimation
            camera1,
            camera2,
            camera3,
            camera4,
            nvr,  # Jetson NVR for ROS bag recording
            # viz,  # Re-enabled for testing
            record,
            ai_launch,
            # matplotlib_plots,  # Added matplotlib plotting capability
            blueboat,
        ]
    )
