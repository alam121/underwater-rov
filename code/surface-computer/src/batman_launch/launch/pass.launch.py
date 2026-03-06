"""
DEPRECATED: pass.launch.py

This launch file is no longer needed. Joystick passthrough functionality
has been integrated directly into batman_interface_node with the
'direct_joystick_mode' parameter.

MIGRATION:
- OLD: joy_node → atl_passthrough_node → teensy_interface_node
- NEW: joy_node → batman_interface_node (direct mode)

To configure servo trims, add parameters to batman_interface_node in
hardware_interface.launch.py:

    Node(
        package='batman_interface',
        executable='batman_interface_node',
        parameters=[{
            'direct_joystick_mode': True,
            'servoTrim1': 0.0,
            'servoTrim2': 0.0,
            'servoTrim3': 0.0,
            'servoTrim4': 0.0,
        }],
        output='screen'
    )

This file is kept for backward compatibility but returns an empty launch description.
"""

from launch import LaunchDescription


def generate_launch_description():
    # Return empty launch description - joystick handling is now in batman_interface
    return LaunchDescription([])