#!/usr/bin/env python3
"""
Unified Camera Launch File
Parameterized launch file for any camera (1-4)
Usage: ros2 launch batman_launch cameras.launch.py camera_id:=1 port:=5600
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    """
    Generate launch description for a single camera with configurable parameters.
    
    Launch Arguments:
        camera_id: Camera identifier (default: '1')
        port: UDP port for video stream (default: '5600')
        jpeg_quality: JPEG compression quality 1-100 (default: '10')
    """
    
    # Two in-file pipeline options are provided below. Toggle which one is active
    # by commenting/uncommenting the alternative line. This avoids passing long
    # launch arguments and keeps config simple.

    # H264 (default) - uncomment this line to enable H264 pipeline
    # pipeline_suffix = TextSubstitution(text=' ! application/x-rtp, encoding-name=H264 ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert')

    # MJPG (example) - uncomment this line to enable MJPG pipeline
    pipeline_suffix = TextSubstitution(text=' ! application/x-rtp, encoding-name=JPEG,payload=26 ! rtpjpegdepay ! jpegdec ! videoconvert')

    return LaunchDescription([
        # Declare launch arguments
        DeclareLaunchArgument(
            'camera_id',
            default_value='1',
            description='Camera identifier (1-4)'
        ),
        
        DeclareLaunchArgument(
            'port',
            default_value='5600',
            description='UDP port for video stream'
        ),
        
        DeclareLaunchArgument(
            'jpeg_quality',
            default_value='10',
            description='JPEG compression quality (1-100, lower = smaller file size)'
        ),
        
        # GSCam Node for camera streaming
        Node(
            package="gscam",
            executable="gscam_node",
            namespace=['cam', LaunchConfiguration('camera_id')],
            name=['gscam', LaunchConfiguration('camera_id')],
            output="screen",
            parameters=[{
                # Build the pipeline by concatenating the udpsrc port, port value, and the suffix
                'gscam_config': [
                    TextSubstitution(text='udpsrc port='),
                    LaunchConfiguration('port'),
                    pipeline_suffix
                ]
            }]
        ),

        # Image Transport Node to republish and compress image
        Node(
            package="image_transport",
            executable="republish",
            namespace=['cam', LaunchConfiguration('camera_id')],
            name="image_compress",
            output="screen",
            arguments=['raw', 'compressed'],
            remappings=[
                ('in', ['/cam', LaunchConfiguration('camera_id'), '/camera/image_raw']),
                ('out', ['/cam', LaunchConfiguration('camera_id'), '/camera/image_compressed'])
            ],
            parameters=[{
                'use_sim_time': False,
                'compressed/format': 'jpeg',
                'compressed/jpeg_quality': LaunchConfiguration('jpeg_quality')
            }]
        )
    ])
