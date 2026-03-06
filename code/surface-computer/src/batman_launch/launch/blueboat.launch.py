from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import SetEnvironmentVariable
import os

def generate_launch_description():
    # Set environment to use FastDDS
    set_rmw = SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    # Get the path to the config file
    config_dir = os.path.join(
        get_package_share_directory('batman_launch'),
        'config'
    )
    config_file = os.path.join(config_dir, 'blueboat_mavros_config.yaml')

    # Define the connection URL for BlueBoat
    # We use port 14551 to avoid conflict with QGC on 14550
    fcu_url = 'udp://:14551@192.168.2.2:14550'

    # For ROS2 MAVROS, we use the mavros_node executable directly
    # This node contains both the Router and UAS components
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        name='mavros',
        output='screen',
        parameters=[
            config_file,  # Load config file first
            {
                'fcu_url': fcu_url,
                'gcs_url': '',  # Empty to disable GCS proxy
                'tgt_system': 1,
                'tgt_component': 1,
                'fcu_protocol': 'v2.0',  # MAVLink 2.0
                # Use allowlist to only load essential plugins
                # This prevents companion_process from loading (which conflicts with sys_status)
                'plugin_allowlist': [
                    'sys_status',
                    'sys_time',
                    'command',
                    'param',
                    'gps',               # raw GPS/fix plugin (gives raw GPS fixes/vel)
                    'global_position',
                    #'local_position',   # Temporarily disabled due to DDS conflict
                    'vfr_hud',           # provides groundspeed/airspeed/heading info
                    #'setpoint_position', # Temporarily disabled due to DDS conflict
                    'imu',
                    #'rc_io',            # Temporarily disabled due to DDS conflict
                    'manual_control',
                    'battery',
                ],
            }
        ]
    )

    return LaunchDescription([
        set_rmw,
        mavros_node
    ])