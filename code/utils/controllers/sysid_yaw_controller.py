

#!/usr/bin/env python3
"""
System Identification Script for YAW Controller

This script runs automated yaw step response experiments to characterize
the yaw control dynamics of your underwater ROV.

Usage:
    python3 sysid_yaw_controller.py --steps 4 --duration 15 --magnitude 30

What it does:
    1. Initializes ROS2 node and subscribers
    2. Sends yaw setpoint commands (step inputs in degrees)
    3. Records sensor data (IMU, depth, DVL, etc.) to ROS bag
    4. Monitors yaw angle and angular velocity in real-time
    5. Automatically enables/disables yaw PID controller

Theory:
    Treats yaw controller as first-order or second-order system:
    - First order: ψ(s) / ψ_cmd(s) = K / (τs + 1)
    - Second order: ψ(s) / ψ_cmd(s) = ω²ₙ / (s² + 2ζωₙs + ω²ₙ)

    We're finding:
        - Time constant τ (or natural frequency ωₙ and damping ratio ζ)
        - Steady-state gain K
        - Rise time, settling time, overshoot
        - Yaw rate limits and saturation behavior
        - Coupling effects with roll (for coordinated turns)
"""

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Float32, UInt16, Float32MultiArray
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
from batman_msgs.msg import InPacket, PIDStatus
import argparse
import time
import sys
import signal
import threading
import math

class YawSysIDExperiment(Node):
    """
    Automated system identification experiment for yaw controller
    """

    def __init__(self, args):
        super().__init__('yaw_sysid_experiment')

        # Experiment parameters
        self.num_steps = args.steps
        self.step_duration = args.duration
        self.step_magnitude = args.magnitude  # degrees
        self.initial_yaw = args.initial_yaw  # degrees (typically current heading)
        self.enable_auto_pid = not args.manual_pid
        self.verbose = args.verbose
        # Optional PID gains passed from CLI as three floats: P I D
        self.pid_gains = tuple(args.pid) if getattr(args, 'pid', None) is not None else None

        # Publishers
        self.yaw_setpoint_pub = self.create_publisher(Float32, '/set_yaw', 10)
        self.yaw_pid_pub = self.create_publisher(Float32MultiArray, '/yaw_pid_values', 10)
        self.button_mask_pub = self.create_publisher(UInt16, '/joy/buttons_mask', 10)
        self.servos_input_pub = self.create_publisher(InPacket, '/servos_input', 10)

        # Subscribers for monitoring
        # depth is published as a plain Float32 (meters) by the batman stack
        self.depth_sub = self.create_subscription(Float32, '/depth', self.depth_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.dvl_sub = self.create_subscription(Twist, '/dvl_velocity', self.dvl_callback, 10)
        self.pid_status_sub = self.create_subscription(PIDStatus, '/pid_status', self.pid_status_callback, 10)

        # State variables
        self.current_depth = None
        self.current_pitch = None  # degrees
        self.current_roll = None   # degrees
        self.current_yaw = None    # degrees
        self.yaw_rate = None       # deg/s
        self.dvl_velocity = None
        self.roll_enabled = None   # PID status from Teensy
        self.depth_enabled = None  # PID status from Teensy
        self.pitch_enabled = None  # PID status from Teensy
        self.yaw_enabled = None    # PID status from Teensy
        # Rate (Hz) to republish active setpoint during steps
        self.publish_rate = getattr(args, 'publish_rate', 1.0)
        self.experiment_active = False
        self.data_lock = threading.Lock()

        self.get_logger().info('='*60)
        self.get_logger().info('YAW CONTROLLER SYSTEM IDENTIFICATION EXPERIMENT')
        self.get_logger().info('='*60)
        self.get_logger().info(f'Number of steps: {self.num_steps}')
        self.get_logger().info(f'Step duration: {self.step_duration} seconds')
        self.get_logger().info(f'Step magnitude: ±{self.step_magnitude}°')
        self.get_logger().info(f'Initial yaw setpoint: {self.initial_yaw}°')
        self.get_logger().info(f'Auto PID enable: {self.enable_auto_pid}')
        self.get_logger().info('='*60)

    def depth_callback(self, msg):
        """Store current depth measurement"""
        with self.data_lock:
            try:
                self.current_depth = float(msg.data)
            except Exception:
                try:
                    self.current_depth = float(msg.depth)
                except Exception:
                    self.current_depth = None

    def imu_callback(self, msg):
        """Store current attitude and angular velocity"""
        # Convert quaternion to Euler angles
        q = msg.orientation

        # Roll (x-axis rotation)
        sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        # Pitch (y-axis rotation)
        sinp = 2 * (q.w * q.y - q.z * q.x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)

        # Yaw (z-axis rotation)
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        # Angular velocity (already in body frame)
        yaw_rate_rad_s = msg.angular_velocity.z

        with self.data_lock:
            self.current_pitch = math.degrees(pitch)
            self.current_roll = math.degrees(roll)
            self.current_yaw = math.degrees(yaw)
            self.yaw_rate = math.degrees(yaw_rate_rad_s)

    def dvl_callback(self, msg):
        """Store DVL velocity"""
        with self.data_lock:
            self.dvl_velocity = (msg.linear.x, msg.linear.y, msg.linear.z)

    def pid_status_callback(self, msg):
        """Store current PID status from Teensy"""
        with self.data_lock:
            self.roll_enabled = msg.roll_enabled
            self.depth_enabled = msg.depth_enabled
            self.pitch_enabled = msg.pitch_enabled
            self.yaw_enabled = msg.yaw_enabled

    def enable_roll_controller(self):
        """
        Enable the roll PID controller for stability during experiments.
        According to packet.h: BUTTON_ROLL_ENABLE = (1u << 0) = bit 0
        Uses Teensy as ground truth - checks current state before sending commands.
        """
        # Check if already enabled
        with self.data_lock:
            if self.roll_enabled is True:
                self.get_logger().info('✓ Roll controller already enabled')
                return

        # Send a burst of enable messages to improve chance of delivery
        self._publish_button_burst((1 << 0), rate=5, duration=2.0,
                                   label='Roll controller ENABLE (for stability)')

        # Wait for Teensy confirmation
        self.get_logger().info('⏳ Waiting for Teensy confirmation...')
        start_time = time.time()
        while time.time() - start_time < 3.0:
            with self.data_lock:
                if self.roll_enabled is True:
                    self.get_logger().info('✓ Roll controller enabled (confirmed by Teensy)')
                    return
            time.sleep(0.1)

        self.get_logger().warn('⚠️  Roll controller enable command sent but Teensy confirmation not received')

    def disable_roll_controller(self):
        """
        Disable the roll PID controller.
        According to packet.h: BUTTON_ROLL_DISABLE = (1u << 1) = bit 1
        Uses Teensy as ground truth - checks current state before sending commands.
        """
        # Check if already disabled
        with self.data_lock:
            if self.roll_enabled is False:
                self.get_logger().info('✓ Roll controller already disabled')
                return

        # Send a burst of disable messages to improve chance of delivery
        self._publish_button_burst((1 << 1), rate=5, duration=2.0,
                                   label='Roll controller DISABLE')

        # Wait for Teensy confirmation
        self.get_logger().info('⏳ Waiting for Teensy confirmation...')
        start_time = time.time()
        while time.time() - start_time < 3.0:
            with self.data_lock:
                if self.roll_enabled is False:
                    self.get_logger().info('✓ Roll controller disabled (confirmed by Teensy)')
                    return
            time.sleep(0.1)

        self.get_logger().warn('⚠️  Roll controller disable command sent but Teensy confirmation not received')

    def enable_yaw_controller(self):
        """
        Enable the yaw PID controller by publishing button mask bit.
        According to packet.h: BUTTON_YAW_ENABLE = (1u << 15) = bit 15
        Uses Teensy as ground truth - checks current state before sending commands.
        """
        # Check if already enabled
        with self.data_lock:
            if self.yaw_enabled is True:
                self.get_logger().info('✓ Yaw controller already enabled')
                return

        # Send a burst of enable messages to improve chance of delivery
        self._publish_button_burst((1 << 15), rate=5, duration=2.0,
                                   label='Yaw controller ENABLE')

        # Wait for Teensy confirmation
        self.get_logger().info('⏳ Waiting for Teensy confirmation...')
        start_time = time.time()
        while time.time() - start_time < 3.0:
            with self.data_lock:
                if self.yaw_enabled is True:
                    self.get_logger().info('✓ Yaw controller enabled (confirmed by Teensy)')
                    return
            time.sleep(0.1)

        self.get_logger().warn('⚠️  Yaw controller enable command sent but Teensy confirmation not received')

    def disable_yaw_controller(self):
        """
        Disable the yaw PID controller by publishing button mask bit.
        According to packet.h: BUTTON_YAW_DISABLE = (1u << 11) = bit 11
        Uses Teensy as ground truth - checks current state before sending commands.
        """
        # Check if already disabled
        with self.data_lock:
            if self.yaw_enabled is False:
                self.get_logger().info('✓ Yaw controller already disabled')
                return

        # Send a burst of disable messages to improve chance of delivery
        self._publish_button_burst((1 << 11), rate=5, duration=2.0,
                                   label='Yaw controller DISABLE')

        # Wait for Teensy confirmation
        self.get_logger().info('⏳ Waiting for Teensy confirmation...')
        start_time = time.time()
        while time.time() - start_time < 3.0:
            with self.data_lock:
                if self.yaw_enabled is False:
                    self.get_logger().info('✓ Yaw controller disabled (confirmed by Teensy)')
                    return
            time.sleep(0.1)

        self.get_logger().warn('⚠️  Yaw controller disable command sent but Teensy confirmation not received')

    def _publish_button_burst(self, value, rate=5, duration=2.0, label=None):
        """Publish the same UInt8 button-mask value repeatedly (burst).

        Default: 5 Hz for 2 seconds to improve delivery over UDP/ROS links.
        """
        label = label or f'button mask {value}'
        repeats = max(1, int(rate * duration))
        interval = 1.0 / float(max(0.1, rate))
        self.get_logger().info(f'→ Sending {repeats}x {label} msgs @ {rate}Hz')
        for _ in range(repeats):
            # Publish InPacket for Teensy
            in_packet = InPacket()
            in_packet.buttons_mask = int(value)
            self.servos_input_pub.publish(in_packet)
            
            # Publish UInt16 for UI
            ui_msg = UInt16()
            ui_msg.data = int(value)
            self.button_mask_pub.publish(ui_msg)
            
            time.sleep(interval)
        self.get_logger().info(f'✓ Finished sending {label} burst')

    def set_yaw_setpoint(self, yaw_degrees):
        """Send yaw setpoint command to controller"""
        msg = Float32()
        msg.data = float(yaw_degrees)
        self.yaw_setpoint_pub.publish(msg)
        self.get_logger().info(f'→ Yaw setpoint: {yaw_degrees:.1f}°')

    def set_yaw_pid_gains(self, p, i, d):
        """Send PID gains to yaw controller"""
        msg = Float32MultiArray()
        msg.data = [float(p), float(i), float(d)]
        self.yaw_pid_pub.publish(msg)
        self.get_logger().info(f'→ Yaw PID gains: P={p:.4f}, I={i:.4f}, D={d:.4f}')

    def wait_for_sensors(self, timeout=10.0):
        """Wait for all sensors to start publishing data"""
        self.get_logger().info('⏳ Waiting for sensor data...')
        start_time = time.time()

        while (time.time() - start_time) < timeout:
            with self.data_lock:
                if (self.current_depth is not None and
                    self.current_pitch is not None and
                    self.current_roll is not None and
                    self.current_yaw is not None and
                    self.yaw_rate is not None and
                    self.roll_enabled is not None):
                    self.get_logger().info('✓ All sensors active')
                    return True
            time.sleep(0.1)

        self.get_logger().error('✗ Timeout waiting for sensors!')
        return False

    def print_status(self):
        """Print current system status"""
        with self.data_lock:
            depth = self.current_depth if self.current_depth is not None else -999
            pitch = self.current_pitch if self.current_pitch is not None else -999
            roll = self.current_roll if self.current_roll is not None else -999
            yaw = self.current_yaw if self.current_yaw is not None else -999
            yaw_rate = self.yaw_rate if self.yaw_rate is not None else -999
            roll_pid = 'ON' if self.roll_enabled else 'OFF' if self.roll_enabled is not None else 'UNK'
            depth_pid = 'ON' if self.depth_enabled else 'OFF' if self.depth_enabled is not None else 'UNK'
            pitch_pid = 'ON' if self.pitch_enabled else 'OFF' if self.pitch_enabled is not None else 'UNK'
            yaw_pid = 'ON' if self.yaw_enabled else 'OFF' if self.yaw_enabled is not None else 'UNK'

        status = f'Yaw: {yaw:6.1f}° ({yaw_rate:+6.1f}°/s) | '
        status += f'Roll: {roll:6.1f}° | Pitch: {pitch:6.1f}° | Depth: {depth:5.2f}m | '
        status += f'PIDs: R:{roll_pid} D:{depth_pid} P:{pitch_pid} Y:{yaw_pid}'

        if self.dvl_velocity is not None:
            vx, vy, vz = self.dvl_velocity
            status += f' | DVL: ({vx:+.2f}, {vy:+.2f}, {vz:+.2f}) m/s'

        self.get_logger().info(status)

    def run_experiment(self):
        """Main experiment loop"""

        # Wait for sensors
        if not self.wait_for_sensors():
            return False

        self.print_status()

        # Optional: Set PID gains (you can modify these based on your tuning)
        if self.enable_auto_pid:
            self.get_logger().info('\n📋 Setting PID gains...')
            # Use CLI-provided gains if present, otherwise fall back to defaults
            if self.pid_gains is not None:
                p, i, d = self.pid_gains
                self.get_logger().info(f'Using PID from CLI: P={p}, I={i}, D={d}')
                self.set_yaw_pid_gains(p=p, i=i, d=d)
            else:
                self.get_logger().info('Using default PID gains')
                # These are example gains - adjust based on your vehicle!
                # Yaw typically needs lower gains than roll due to slower response
                self.set_yaw_pid_gains(p=0.8, i=0.02, d=0.15)
            time.sleep(1.0)

        # Enable yaw controller and ensure roll stability
        self.get_logger().info('\n🚀 Starting experiment...')
        # short pause to allow initial publishers to flush
        time.sleep(0.2)

        if self.enable_auto_pid:
            self.enable_yaw_controller()
            time.sleep(0.2)
            # Ensure roll PID is enabled for stability
            self.enable_roll_controller()
            time.sleep(0.2)

        # If initial_yaw is 'current', use the current measured yaw
        if self.initial_yaw == 'current':
            with self.data_lock:
                if self.current_yaw is not None:
                    self.initial_yaw = self.current_yaw
                else:
                    self.initial_yaw = 0.0
            self.get_logger().info(f'Using current yaw as initial: {self.initial_yaw:.1f}°')

        # Set initial yaw and proceed without long stabilization
        self.get_logger().info(f'\n📍 Setting initial yaw: {self.initial_yaw}°')
        self.set_yaw_setpoint(self.initial_yaw)
        # Skip lengthy stabilization phase in quick experiments; print one status
        self.print_status()

        self.experiment_active = True

        # Run step responses
        for step_num in range(self.num_steps):
            self.get_logger().info('\n' + '='*60)
            self.get_logger().info(f'STEP {step_num + 1} of {self.num_steps}')
            self.get_logger().info('='*60)

            # Alternate between yaw left (CCW) and yaw right (CW)
            if step_num % 2 == 0:
                target_yaw = self.initial_yaw + self.step_magnitude
                direction = 'YAW RIGHT (CW, turn starboard)'
            else:
                target_yaw = self.initial_yaw - self.step_magnitude
                direction = 'YAW LEFT (CCW, turn port)'

            # Normalize yaw to [-180, 180]
            while target_yaw > 180:
                target_yaw -= 360
            while target_yaw < -180:
                target_yaw += 360

            self.get_logger().info(f'→ Target: {target_yaw:.1f}° ({direction})')
            self.set_yaw_setpoint(target_yaw)

            # Monitor response for step duration and republish setpoint periodically
            start_time = time.time()
            last_pub = time.time()
            publish_interval = 1.0 / max(0.1, self.publish_rate)
            max_yaw_rate = 0.0

            while (time.time() - start_time) < self.step_duration:
                time.sleep(1.0)

                # Republish active setpoint at requested rate so analysis sees held setpoint
                if (time.time() - last_pub) >= publish_interval:
                    self.set_yaw_setpoint(target_yaw)
                    last_pub = time.time()

                # Track maximum yaw rate during step
                with self.data_lock:
                    if self.yaw_rate is not None:
                        max_yaw_rate = max(max_yaw_rate, abs(self.yaw_rate))

                if self.verbose or int(time.time() - start_time) % 3 == 0:
                    elapsed = time.time() - start_time
                    self.get_logger().info(f'  [{elapsed:.1f}s/{self.step_duration}s]')
                    self.print_status()

            self.get_logger().info(f'  Max yaw rate during step: {max_yaw_rate:.2f}°/s')

            # Brief pause between steps
            if step_num < self.num_steps - 1:
                self.get_logger().info('⏸️  Pausing 3s before next step...')
                time.sleep(3.0)

        # Return to initial heading
        self.get_logger().info('\n' + '='*60)
        self.get_logger().info('EXPERIMENT COMPLETE - Returning to initial heading')
        self.get_logger().info('='*60)
        self.set_yaw_setpoint(self.initial_yaw)
        time.sleep(5.0)

        # Disable controller if we enabled it
        if self.enable_auto_pid:
            self.disable_yaw_controller()
            # Note: Keep roll PID enabled for safety

        self.experiment_active = False
        self.get_logger().info('✓ Experiment finished successfully!')
        self.print_status()

        return True


def main():
    parser = argparse.ArgumentParser(
        description='Automated yaw controller system identification experiment',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Basic 4-step experiment with ±30° yaw changes
  python3 sysid_yaw_controller.py

  # 6 steps with ±45° yaw changes, 20s per step
  python3 sysid_yaw_controller.py --steps 6 --magnitude 45 --duration 20

  # Start from current heading
  python3 sysid_yaw_controller.py --initial-yaw current

  # Manual PID control (don't auto-enable controller)
  python3 sysid_yaw_controller.py --manual-pid

  # Verbose output with custom PID gains
  python3 sysid_yaw_controller.py --verbose --pid 0.8 0.02 0.15

NOTE: Start recording a ROS bag BEFORE running this script:
  ros2 bag record -a -o yaw_sysid_YYYYMMDD_HHMMSS

SAFETY: Monitor roll and pitch during yaw maneuvers to detect coupling
effects. Yaw changes should not significantly affect depth or attitude.

IMPORTANT: Roll PID remains enabled for vehicle stability during yaw experiments.
        """)

    parser.add_argument('--steps', type=int, default=4,
                       help='Number of step responses to perform (default: 4)')
    parser.add_argument('--duration', type=float, default=15.0,
                       help='Duration of each step in seconds (default: 15)')
    parser.add_argument('--magnitude', type=float, default=30.0,
                       help='Step magnitude in degrees (default: 30.0)')
    parser.add_argument('--initial-yaw', default='current',
                       help='Initial/nominal yaw in degrees or "current" (default: current)')
    parser.add_argument('--manual-pid', action='store_true',
                       help='Do not auto-enable yaw PID (manual control)')
    parser.add_argument('--verbose', action='store_true',
                       help='Print status every second')
    parser.add_argument('--pid', nargs=3, type=float, metavar=('P','I','D'), default=None,
                       help='Optional PID gains to send at start: --pid P I D (e.g. --pid 0.8 0.02 0.15)')
    parser.add_argument('--publish-rate', type=float, default=1.0,
                       help='Rate (Hz) at which to republish active setpoint during steps (default: 1.0)')

    args = parser.parse_args()

    # Convert initial_yaw to float if numeric
    if args.initial_yaw != 'current':
        try:
            args.initial_yaw = float(args.initial_yaw)
        except ValueError:
            print(f"ERROR: --initial-yaw must be a number or 'current', got: {args.initial_yaw}")
            sys.exit(1)

    # Validate inputs
    if abs(args.magnitude) > 90:
        print(f"WARNING: Large yaw magnitude ({args.magnitude}°) may be unsafe!")
        response = input("Continue? (y/N): ")
        if response.lower() != 'y':
            sys.exit(0)

    # Initialize ROS
    rclpy.init()

    node = YawSysIDExperiment(args)
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    # Start spinning in a separate thread
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Handle Ctrl+C gracefully
    def signal_handler(sig, frame):
        node.get_logger().warn('\n⚠️  Experiment interrupted by user!')
        if node.experiment_active:
            node.get_logger().info('Disabling yaw controller and returning to initial heading...')
            node.set_yaw_setpoint(node.initial_yaw if isinstance(node.initial_yaw, (int, float)) else 0.0)
            time.sleep(1.0)
            node.disable_yaw_controller()
            # Keep roll PID enabled for safety
        node.get_logger().info('Shutting down...')
        executor.shutdown()
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)

    try:
        # Run the experiment
        success = node.run_experiment()

        # Wait a bit before shutting down
        time.sleep(2.0)

        # Shutdown
        executor.shutdown()
        rclpy.shutdown()

        sys.exit(0 if success else 1)

    except Exception as e:
        node.get_logger().error(f'Experiment failed: {e}')
        import traceback
        traceback.print_exc()

        if node.experiment_active and node.enable_auto_pid:
            node.get_logger().info('Emergency: returning to initial heading...')
            node.set_yaw_setpoint(node.initial_yaw if isinstance(node.initial_yaw, (int, float)) else 0.0)
            time.sleep(1.0)
            node.disable_yaw_controller()
            # Keep roll PID enabled for safety

        executor.shutdown()
        rclpy.shutdown()
        sys.exit(1)


if __name__ == '__main__':
    main()
