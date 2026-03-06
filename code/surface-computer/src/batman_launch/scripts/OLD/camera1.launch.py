from launch import LaunchDescription
from launch_ros.actions import Node

# DEPRECATED: This file is deprecated. Use cameras.launch.py instead:
# ros2 launch batman_launch cameras.launch.py camera_id:=1 port:=5600
#
# To test camera 
# gst-launch-1.0 udpsrc port=5600 ! application/x-rtp, encoding-name=H264 ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! autovideosink

def generate_launch_description():
    return LaunchDescription([

        # GSCam Node for camera 1 (using ROS parameter)
        Node(
            package="gscam",
            executable="gscam_node",
            namespace='cam1',
            name="gscam1",
            output="screen",
            parameters=[{
                'gscam_config': 'udpsrc port=5600 ! application/x-rtp, encoding-name=H264 ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert'
            }]
        ),

        # Image Transport Node to republish and compress image from /cam1/camera/image_raw
        Node(
            package="image_transport",
            executable="republish",
            namespace='cam1',
            name="image_compress",
            output="screen",
            arguments=['raw', 'compressed'],
            remappings=[
                ('in', '/cam1/camera/image_raw'),  # Subscribe to the correct raw image topic
                ('out', '/cam1/camera/image_compressed')  # The default compressed topic
            ],
            parameters=[{
                'use_sim_time': 'false',
                'compressed/format': 'jpeg',  # Compression format
                'compressed/jpeg_quality': 10  # JPEG quality
            }]
        )
    ])
