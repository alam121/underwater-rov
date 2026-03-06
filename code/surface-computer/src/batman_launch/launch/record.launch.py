import launch
import os
from datetime import datetime


def generate_launch_description():
    # Generate a unique directory name based on the current date and time
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output_dir = os.path.expanduser(f"~/ROSBAGS/rosbag_{timestamp}")

    return launch.LaunchDescription(
        [
            launch.actions.ExecuteProcess(
                cmd=[
                    "ros2",
                    "bag",
                    "record",
                    "-o",
                    output_dir,  # Specify the unique output directory
                    # Storage Configuration - SQLite3 (db3)
                    # NOTE: MCAP not available in this ROS2 installation, using sqlite3
                    "-s",
                    "sqlite3",  # Storage format (default - db3)
                    # Sensors (record at native rates - DO NOT downsample for analysis)
                    "/depth",  # ~10-50 Hz - depth sensor
                    "/depth_marker",  # depth visualization/markers
                    "/depth_pid_active",  # depth PID active flag
                    "/imu",  # ~100-200 Hz - HIGH FREQUENCY needed for control analysis
                    "/ping",  # ~1-10 Hz - secondary sonar/ping sensor
                    "/out_packet",  # batman out packet from hardware
                    # Control Topics
                    "/joy",  # ~20 Hz - joystick input commands
                    "/joy/buttons_mask",  # joystick button masks
                    "/joy/set_feedback",  # joystick feedback commands
                    "/servos_input",  # ~20-50 Hz - servo commands sent to hardware
                    # Widget data
                    "/roll_pid_values",
                    "/roll_pid_active",
                    "/set_roll_angle",
                    "/depth_pid_values",
                    "/depth_pid_active",
                    "/pitch_pid_values",
                    "/set_depth",
                    "/set_pitch",
                    "/set_yaw",
                    "/ai_depth_enable",
                    "/yaw_pid_active",
                    "/yaw_pid_values",
                    # dvl
                    "/dvl_velocity",
                    "/dvl_odom",
                    "/dvl_altitude",
                    "/dvl_dr_pose",
                    "/dvl_status",
                    # EKF
                    "/odometry/filtered",  # EKF fused odometry
                    "/ekf/pose",
                    # Camera Feeds (compressed to save bandwidth/storage)
                    "/cam1/camera/image_raw/compressed",
                    "/cam2/camera/image_raw/compressed",
                    "/cam3/camera/image_raw/compressed",
                    "/cam4/camera/image_raw/compressed",
                    # AI/Processing
                    "/processed_image_topic",  # AI processed/annotated images
                    # Other useful topics
                    "/desired_pitch",
                    "/parameter_events",
                    "/rosout",
                    "/diagnostics",
                    "/tf",
                    "/tf_static",
                    "/uas1/mavlink_sink",
                    "/uas1/mavlink_source",
                    # MAVROS topics requested for recording
                    "/mavros/battery",
                    "/mavros/estimator_status",
                    "/mavros/extended_state",
                    "/mavros/home_position/home",
                    "/mavros/state",
                    "/mavros/status_event",
                    "/mavros/statustext/recv",
                    "/mavros/statustext/send",
                    "/mavros/time_reference",
                    "/mavros/timesync_status",
                    # Topics under the /mavros/mavros namespace (as present on your system)
                    "/mavros/mavros/data",
                    "/mavros/mavros/data_raw",
                    "/mavros/mavros/odom",
                    "/mavros/mavros/send",
                    "/mavros/mavros/out",
                    "/mavros/mavros/set_gp_origin",
                    "/mavros/mavros/event",
                    "/mavros/mavros/override",
                    "/mavros/mavros/static_pressure",
                    "/mavros/mavros/accel",
                    "/mavros/mavros/global",
                    "/mavros/mavros/pose",
                    "/mavros/mavros/temperature_baro",
                    "/mavros/mavros/cmd_vel",
                    "/mavros/mavros/cmd_vel_unstamped",
                    "/mavros/mavros/compass_hdg",
                    "/mavros/mavros/control",
                    "/mavros/mavros/diff_pressure",
                    "/mavros/mavros/gp_lp_offset",
                    "/mavros/mavros/gp_origin",
                    "/mavros/mavros/in",
                    "/mavros/mavros/local",
                    "/mavros/mag",
                    "/mavros/pose_cov",
                    "/mavros/raw/fix",
                    "/mavros/raw/gps_vel",
                    "/mavros/raw/satellites",
                    "/mavros/rel_alt",
                    "/mavros/temperature_imu",
                    "/mavros/velocity_body",
                    "/mavros/velocity_body_cov",
                    "/mavros/velocity_local",
                    "/mavros/vfr_hud",
                    "/mavros/sys_status",
                ],
                output="screen",
            )
        ]
    )


if __name__ == "__main__":
    generate_launch_description()
