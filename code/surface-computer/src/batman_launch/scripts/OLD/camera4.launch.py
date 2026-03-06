from launch import LaunchDescription
from launch_ros.actions import Node

# DEPRECATED: This file is deprecated. Use cameras.launch.py instead:
# ros2 launch batman_launch cameras.launch.py camera_id:=4 port:=5603

def generate_launch_description():

    return LaunchDescription([

        # GSCam Node for camera 4 (using ROS parameter)
        Node(
            package="gscam",
            executable="gscam_node",
            namespace='cam4',
            name="gscam4",
            output="screen",
            parameters=[{
                'gscam_config': 'udpsrc port=5603 ! application/x-rtp, encoding-name=H264 ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert'
            }]
        ),

        # Image Transport Node to republish and compress image from /cam4/camera/image_raw
        Node(
            package="image_transport",
            executable="republish",
            name="image_compress",
            namespace='cam4',
            output="screen",
            arguments=['raw', 'compressed'],
            remappings=[
                ('in', '/cam4/camera/image_raw'),
                ('out', '/cam4/camera/image_compressed')
            ],
            parameters=[{
                'use_sim_time': 'false',
                'compressed/format': 'jpeg',
                'compressed/jpeg_quality': 10  # JPEG quality
            }]
        )
    ])
