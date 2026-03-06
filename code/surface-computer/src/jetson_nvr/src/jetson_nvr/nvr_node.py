import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool
from std_msgs.msg import String
import datetime
import os
import subprocess


class JetsonNVR(Node):
    """
    ROS 2 Node managing ROS bag recording on demand via service calls.
    """

    # --- 1. CORE LOGIC METHODS (Called by service callback) ---

    def start_recording(self):
        if self.is_recording:
            return True, "Recording already active"

        self.get_logger().info("Starting ROS bag recording...")

        timestamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        filename = f"Dive_{timestamp}"
        bag_path = os.path.join(self.save_dir, filename)

        # Topics to record for SfM and analysis
        topics = [
            "/imu",
            "/depth",
            "/dvl_velocity",
            "/cam1/camera/image_raw",
            "/cam2/camera/image_raw",
            "/out_packet",
            "/joy/buttons_mask",
        ]

        command = ["ros2", "bag", "record", "-o", bag_path] + topics
        try:
            self.bag_process = subprocess.Popen(command)
            self.is_recording = True
            self.get_logger().info(f"ROS bag recording started: {bag_path}")
            return True, f"Recording started successfully: {bag_path}"
        except Exception as e:
            self.get_logger().error(f"Failed to start recording: {e}")
            return False, f"Failed to start recording: {e}"

    def stop_recording(self):
        if not self.is_recording:
            return True, "Recording already stopped"

        self.get_logger().info("Stopping ROS bag recording...")
        if self.bag_process:
            try:
                self.bag_process.terminate()
                self.bag_process.wait(timeout=5.0)
                self.is_recording = False
                self.get_logger().info("ROS bag recording stopped.")
                return True, "Recording stopped successfully"
            except subprocess.TimeoutExpired:
                self.bag_process.kill()
                self.bag_process.wait()
                self.is_recording = False
                self.get_logger().warn("Recording forcefully stopped after timeout")
                return True, "Recording stopped (forcefully)"
            except Exception as e:
                self.get_logger().error(f"Error stopping recording: {e}")
                return False, f"Error stopping recording: {e}"
        else:
            self.is_recording = False
            return True, "Recording stopped (no process was running)"

    def recording_service_callback(self, request, response):
        """Service callback to start/stop recording"""
        if request.data:
            # Start recording
            success, message = self.start_recording()
        else:
            # Stop recording
            success, message = self.stop_recording()

        response.success = success
        response.message = message
        return response

    def publish_status(self):
        msg = String()
        msg.data = "RECORDING ROSBAG" if self.is_recording else "IDLE"
        self.status_pub.publish(msg)

    # --- 2. CONSTRUCTOR (MUST BE AT THE END) ---
    def __init__(self):
        super().__init__("jetson_nvr_node")

        # --- CONFIG ---
        self.save_dir = os.path.expanduser("~/ROSBAGS")
        if not os.path.exists(self.save_dir):
            os.makedirs(self.save_dir)

        # Recording state
        self.is_recording = False
        self.bag_process = None

        # --- ROS INTERFACE ---
        # Service for controlling recording
        self.recording_service = self.create_service(
            SetBool, "recording_control", self.recording_service_callback
        )
        self.get_logger().info("Recording service created: recording_control")

        self.status_pub = self.create_publisher(String, "/tuv/status", 10)
        self.timer = self.create_timer(1.0, self.publish_status)

        self.get_logger().info(
            "Jetson NVR Ready for ROS bag recording on demand via service calls."
        )


def main(args=None):
    rclpy.init(args=args)
    node = JetsonNVR()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
