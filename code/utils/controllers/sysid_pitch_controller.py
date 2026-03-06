#!/usr/bin/env python3
"""
System Identification Script for PITCH Controller

This script runs automated pitch step response experiments to characterize
the pitch control dynamics of your underwater ROV.

Usage:
    python3 sysid_pitch_controller.py --steps 4 --duration 20 --magnitude 15

What it does:
    1. Initializes ROS2 node and subscribers
    2. Sends pitch setpoint commands (step inputs in degrees)
    3. Records sensor data (IMU, depth, DVL, etc.) to ROS bag
    4. Monitors pitch angle and angular velocity in real-time
    5. Automatically enables/disables pitch PID controller

Theory:
    Treats pitch controller as first-order or second-order system:
    - First order: θ(s) / θ_cmd(s) = K / (τs + 1)
    - Second order: θ(s) / θ_cmd(s) = ω²ₙ / (s² + 2ζωₙs + ω²ₙ)

    We're finding:
        - Time constant τ (or natural frequency ωₙ and damping ratio ζ)
        - Steady-state gain K
        - Rise time, settling time, overshoot, oscillation frequency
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

class PitchSysIDExperiment(Node):
    """
    Automated system identification experiment for pitch controller
    """

    def __init__(self, args):
        super().__init__('pitch_sysid_experiment')

        # Experiment parameters
        self.num_steps = args.steps
        self.step_duration = args.duration
        self.step_magnitude = args.magnitude  # degrees
        self.initial_pitch = args.initial_pitch  # degrees
        self.enable_auto_pid = not args.manual_pid
        self.verbose = args.verbose
        # Optional PID gains passed from CLI as three floats: P I D
        self.pid_gains = tuple(args.pid) if getattr(args, 'pid', None) is not None else None

        # Publishers
        self.pitch_setpoint_pub = self.create_publisher(Float32, '/set_pitch', 10)
        self.pitch_pid_pub = self.create_publisher(Float32MultiArray, '/pitch_pid_values', 10)

        # Publish InPacket to servos_input for button control
        self.servos_input_pub = self.create_publisher(InPacket, 'servos_input', 10)
        # Also publish to /joy/buttons_mask for UI updates
        self.button_mask_pub = self.create_publisher(UInt16, '/joy/buttons_mask', 10)

        # Subscribers for monitoring
        # depth is published as a plain Float32 (meters) by the batman stack
        self.depth_sub = self.create_subscription(Float32, '/depth', self.depth_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.dvl_sub = self.create_subscription(Twist, '/dvl_velocity', self.dvl_callback, 10)
        self.desired_pitch_sub = self.create_subscription(Float32, '/desired_pitch',
                                                          self.desired_pitch_callback, 10)
        self.pid_status_sub = self.create_subscription(PIDStatus, '/pid_status', self.pid_status_callback, 10)

        # State variables
        self.current_depth = None
        self.current_pitch = None  # degrees
        self.current_roll = None   # degrees
        self.pitch_rate = None     # deg/s
        self.desired_pitch = None  # PID output (degrees)
        self.dvl_velocity = None
        self.pid_status = None  # PID status from Teensy (structured message)
        # Rate (Hz) to republish active setpoint during steps
        self.publish_rate = getattr(args, 'publish_rate', 1.0)
        self.experiment_active = False
        self.data_lock = threading.Lock()

        self.get_logger().info('='*60)
        self.get_logger().info('PITCH CONTROLLER SYSTEM IDENTIFICATION EXPERIMENT')
        self.get_logger().info('='*60)
        self.get_logger().info(f'Number of steps: {self.num_steps}')
        self.get_logger().info(f'Step duration: {self.step_duration} seconds')
        self.get_logger().info(f'Step magnitude: ±{self.step_magnitude}°')
        self.get_logger().info(f'Initial pitch setpoint: {self.initial_pitch}°')
        self.get_logger().info(f'Auto PID enable: {self.enable_auto_pid}')
        self.get_logger().info('='*60)

    def depth_callback(self, msg):
        """Store current depth measurement"""
        with self.data_lock:
            # depth messages are Float32, value in meters
            try:
                self.current_depth = float(msg.data)
            except Exception:
                # fallback: if an object with .depth exists (older setups), use it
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

        # Angular velocity (already in body frame)
        pitch_rate_rad_s = msg.angular_velocity.y

        with self.data_lock:
            self.current_pitch = math.degrees(pitch)
            self.current_roll = math.degrees(roll)
            self.pitch_rate = math.degrees(pitch_rate_rad_s)

    def dvl_callback(self, msg):
        """Store DVL velocity"""
        with self.data_lock:
            self.dvl_velocity = (msg.linear.x, msg.linear.y, msg.linear.z)

    def desired_pitch_callback(self, msg):
        """Store desired pitch from PID controller output"""
        with self.data_lock:
            self.desired_pitch = msg.data

    def pid_status_callback(self, msg):
        """Store current PID status from Teensy"""
        with self.data_lock:
            self.pid_status = msg

    def enable_roll_controller(self):
        """
        Enable the roll PID controller for stability during experiments.
        According to packet.h: BUTTON_ROLL_ENABLE = (1u << 0) = bit 0
        Now waits for confirmation from Teensy via pid_status topic.
        """
        self.get_logger().info('Enabling roll controller...')
        
        # First check if already enabled
        with self.data_lock:
            if self.pid_status is not None and self.pid_status.roll_enabled:
                self.get_logger().info('✓ Roll controller already enabled')
                return True
        
        # Send enable command
        self._publish_button_burst((1 << 0), rate=5, duration=2.0,
                                   label='Roll controller ENABLE (for stability)')
        
        # Wait for confirmation from Teensy
        timeout = 5.0  # seconds
        start_time = time.time()
        while time.time() - start_time < timeout:
            with self.data_lock:
                if self.pid_status is not None and self.pid_status.roll_enabled:
                    self.get_logger().info('✓ Roll controller confirmed enabled by Teensy')
                    return True
            time.sleep(0.1)
        
        self.get_logger().warn('⚠️  Timeout waiting for roll controller enable confirmation')
        return False

    def disable_roll_controller(self):
        """
        Disable the roll PID controller.
        According to packet.h: BUTTON_ROLL_DISABLE = (1u << 1) = bit 1
        Now waits for confirmation from Teensy via pid_status topic.
        """
        self.get_logger().info('Disabling roll controller...')
        
        # First check if already disabled
        with self.data_lock:
            if self.pid_status is not None and not self.pid_status.roll_enabled:
                self.get_logger().info('✓ Roll controller already disabled')
                return True
        
        # Send disable command
        self._publish_button_burst((1 << 1), rate=5, duration=2.0,
                                   label='Roll controller DISABLE')
        
        # Wait for confirmation from Teensy
        timeout = 5.0  # seconds
        start_time = time.time()
        while time.time() - start_time < timeout:
            with self.data_lock:
                if self.pid_status is not None and not self.pid_status.roll_enabled:
                    self.get_logger().info('✓ Roll controller confirmed disabled by Teensy')
                    return True
            time.sleep(0.1)
        
        self.get_logger().warn('⚠️  Timeout waiting for roll controller disable confirmation')
        return False

    def enable_pitch_controller(self):
        """
        Enable the pitch PID controller by publishing button mask bit.
        According to packet.h: BUTTON_PITCH_ENABLE = (1u << 6) = bit 6
        Now waits for confirmation from Teensy via pid_status topic.
        """
        self.get_logger().info('Enabling pitch controller...')
        
        # First check if already enabled
        with self.data_lock:
            if self.pid_status is not None and self.pid_status.pitch_enabled:
                self.get_logger().info('✓ Pitch controller already enabled')
                return True
        
        # Send enable command
        self._publish_button_burst((1 << 6), rate=5, duration=2.0,
                                   label='Pitch controller ENABLE')
        
        # Wait for confirmation from Teensy
        timeout = 5.0  # seconds
        start_time = time.time()
        while time.time() - start_time < timeout:
            with self.data_lock:
                if self.pid_status is not None and self.pid_status.pitch_enabled:
                    self.get_logger().info('✓ Pitch controller confirmed enabled by Teensy')
                    return True
            time.sleep(0.1)
        
        self.get_logger().warn('⚠️  Timeout waiting for pitch controller enable confirmation')
        return False

    def disable_pitch_controller(self):
        """
        Disable the pitch PID controller by publishing button mask bit.
        According to packet.h: BUTTON_PITCH_DISABLE = (1u << 7) = bit 7
        Now waits for confirmation from Teensy via pid_status topic.
        """
        self.get_logger().info('Disabling pitch controller...')
        
        # First check if already disabled
        with self.data_lock:
            if self.pid_status is not None and not self.pid_status.pitch_enabled:
                self.get_logger().info('✓ Pitch controller already disabled')
                return True
        
        # Send disable command
        self._publish_button_burst((1 << 7), rate=5, duration=2.0,
                                   label='Pitch controller DISABLE')
        
        # Wait for confirmation from Teensy
        timeout = 5.0  # seconds
        start_time = time.time()
        while time.time() - start_time < timeout:
            with self.data_lock:
                if self.pid_status is not None and not self.pid_status.pitch_enabled:
                    self.get_logger().info('✓ Pitch controller confirmed disabled by Teensy')
                    return True
            time.sleep(0.1)
        
        self.get_logger().warn('⚠️  Timeout waiting for pitch controller disable confirmation')
        return False

    def _publish_button_burst(self, value, rate=5, duration=2.0, label=None):
        """Publish the same button-mask value repeatedly (burst).

        This helps overcome occasional UDP/ROS packet loss to the Teensy.
        Default: 5 Hz for 2 seconds (10 messages).
        """
        label = label or f'button mask {value}'
        repeats = max(1, int(rate * duration))
        interval = 1.0 / float(max(0.1, rate))
        self.get_logger().info(f'→ Sending {repeats}x {label} msgs @ {rate}Hz')
        for _ in range(repeats):
            # Publish InPacket to Teensy
            msg = InPacket()
            msg.header = 0x02
            msg.time = 0  # timestamp not critical
            msg.axis1 = 0.0  # yaw
            msg.axis2 = 0.0  # pitch
            msg.axis3 = 0.0  # roll
            msg.buttons_mask = int(value)
            msg.sync = 0
            self.servos_input_pub.publish(msg)
            
            # Also publish UInt16 for UI updates
            ui_msg = UInt16()
            ui_msg.data = int(value)
            self.button_mask_pub.publish(ui_msg)
            
            time.sleep(interval)
        self.get_logger().info(f'✓ Finished sending {label} burst')

    def set_pitch_setpoint(self, pitch_degrees):
        """Send pitch setpoint command to controller"""
        msg = Float32()
        msg.data = float(pitch_degrees)
        self.pitch_setpoint_pub.publish(msg)
        self.get_logger().info(f'→ Pitch setpoint: {pitch_degrees:.1f}°')

    def set_pitch_pid_gains(self, p, i, d):
        """Send PID gains to pitch controller"""
        msg = Float32MultiArray()
        msg.data = [float(p), float(i), float(d)]
        self.pitch_pid_pub.publish(msg)
        self.get_logger().info(f'→ Pitch PID gains: P={p:.4f}, I={i:.4f}, D={d:.4f}')

    def wait_for_sensors(self, timeout=10.0):
        """Wait for all sensors to start publishing data"""
        self.get_logger().info('⏳ Waiting for sensor data...')
        start_time = time.time()

        while (time.time() - start_time) < timeout:
            with self.data_lock:
                if (self.current_depth is not None and
                    self.current_pitch is not None and
                    self.current_roll is not None and
                    self.pitch_rate is not None and
                    self.pid_status is not None):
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
            pitch_rate = self.pitch_rate if self.pitch_rate is not None else -999
            desired = self.desired_pitch if self.desired_pitch is not None else -999
            pid_status = f"R{self.pid_status.roll_enabled},P{self.pid_status.pitch_enabled},D{self.pid_status.depth_enabled},Y{self.pid_status.yaw_enabled}" if self.pid_status is not None else "None"

        status = f'Pitch: {pitch:6.1f}° ({pitch_rate:+6.1f}°/s) | Desired: {desired:6.1f}° | '
        status += f'Depth: {depth:5.2f}m | Roll: {roll:6.1f}°'

        if self.dvl_velocity is not None:
            vx, vy, vz = self.dvl_velocity
            status += f' | DVL_z: {vz:+.2f} m/s'

        # Add PID status
        if self.pid_status is not None:
            roll_pid = self.pid_status.roll_enabled
            pitch_pid = self.pid_status.pitch_enabled
            depth_pid = self.pid_status.depth_enabled
            yaw_pid = self.pid_status.yaw_enabled
        else:
            roll_pid = pitch_pid = depth_pid = yaw_pid = False
        status += f' | PIDs: R{1 if roll_pid else 0} P{1 if pitch_pid else 0} D{1 if depth_pid else 0} Y{1 if yaw_pid else 0}'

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
            # Use gains provided on the CLI if present, otherwise fall back to defaults
            if self.pid_gains is not None:
                p, i, d = self.pid_gains
                self.get_logger().info(f'Using PID from CLI: P={p}, I={i}, D={d}')
                self.set_pitch_pid_gains(p=p, i=i, d=d)
            else:
                # These are example gains - adjust based on your vehicle!
                self.get_logger().info('Using default PID gains')
                self.set_pitch_pid_gains(p=0.8, i=0.02, d=0.15)
            time.sleep(1.0)

        # Enable pitch controller and ensure roll stability
        self.get_logger().info('\n🚀 Starting experiment...')
        # short pause to allow initial publishers to flush
        time.sleep(0.2)

        if self.enable_auto_pid:
            self.enable_pitch_controller()
            time.sleep(0.2)
            # Ensure roll PID is enabled for stability
            self.enable_roll_controller()
            time.sleep(0.2)

        # Set initial pitch and proceed without long stabilization
        self.get_logger().info(f'\n📍 Moving to initial pitch: {self.initial_pitch}°')
        self.set_pitch_setpoint(self.initial_pitch)
        # Skip lengthy stabilization phase in quick experiments; print one status
        self.print_status()

        self.experiment_active = True

        # Run step responses
        for step_num in range(self.num_steps):
            self.get_logger().info('\n' + '='*60)
            self.get_logger().info(f'STEP {step_num + 1} of {self.num_steps}')
            self.get_logger().info('='*60)

            # Alternate between pitch up and pitch down
            if step_num % 2 == 0:
                target_pitch = self.initial_pitch + self.step_magnitude
                direction = 'PITCH UP (nose up, climbing)'
            else:
                target_pitch = self.initial_pitch - self.step_magnitude
                direction = 'PITCH DOWN (nose down, descending)'

            self.get_logger().info(f'→ Target: {target_pitch:.1f}° ({direction})')
            self.set_pitch_setpoint(target_pitch)

            # Monitor response for step duration and republish setpoint periodically
            start_time = time.time()
            last_pub = time.time()
            publish_interval = 1.0 / max(0.1, self.publish_rate)
            max_pitch_rate = 0.0

            while (time.time() - start_time) < self.step_duration:
                time.sleep(1.0)

                # Republish active setpoint at requested rate so analysis sees held setpoint
                if (time.time() - last_pub) >= publish_interval:
                    self.set_pitch_setpoint(target_pitch)
                    last_pub = time.time()

                # Track maximum pitch rate during step
                with self.data_lock:
                    if self.pitch_rate is not None:
                        max_pitch_rate = max(max_pitch_rate, abs(self.pitch_rate))

                if self.verbose or int(time.time() - start_time) % 3 == 0:
                    elapsed = time.time() - start_time
                    self.get_logger().info(f'  [{elapsed:.1f}s/{self.step_duration}s]')
                    self.print_status()

            self.get_logger().info(f'  Max pitch rate during step: {max_pitch_rate:.2f}°/s')

            # Brief pause between steps
            if step_num < self.num_steps - 1:
                self.get_logger().info('⏸️  Pausing 3s before next step...')
                time.sleep(3.0)

        # Return to initial pitch
        self.get_logger().info('\n' + '='*60)
        self.get_logger().info('EXPERIMENT COMPLETE - Returning to initial pitch')
        self.get_logger().info('='*60)
        self.set_pitch_setpoint(self.initial_pitch)
        time.sleep(5.0)

        # Disable controller if we enabled it
        if self.enable_auto_pid:
            self.disable_pitch_controller()
            # Note: Keep roll PID enabled for safety

        self.experiment_active = False
        self.get_logger().info('✓ Experiment finished successfully!')
        self.print_status()

        return True


def main():
    parser = argparse.ArgumentParser(
        description='Automated pitch controller system identification experiment',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Basic 4-step experiment with ±10° pitch changes
  python3 sysid_pitch_controller.py

  # 6 steps with ±15° pitch changes, 25s per step
  python3 sysid_pitch_controller.py --steps 6 --magnitude 15 --duration 25

  # Manual PID control (don't auto-enable controller)
  python3 sysid_pitch_controller.py --manual-pid

  # Verbose output
  python3 sysid_pitch_controller.py --verbose

NOTE: Start recording a ROS bag BEFORE running this script:
  ros2 bag record -a -o pitch_sysid_YYYYMMDD_HHMMSS

IMPORTANT: Monitor depth during pitch experiments! Large pitch angles will
cause the vehicle to climb or dive. Consider enabling depth hold if available.

IMPORTANT: Roll PID remains enabled for vehicle stability during pitch experiments.
        """)

    parser.add_argument('--steps', type=int, default=4,
                       help='Number of step responses to perform (default: 4)')
    parser.add_argument('--duration', type=float, default=20.0,
                       help='Duration of each step in seconds (default: 20)')
    parser.add_argument('--magnitude', type=float, default=10.0,
                       help='Step magnitude in degrees (default: 10.0)')
    parser.add_argument('--initial-pitch', type=float, default=0.0,
                       help='Initial/nominal pitch in degrees (default: 0.0)')
    parser.add_argument('--manual-pid', action='store_true',
                       help='Do not auto-enable pitch PID (manual control)')
    parser.add_argument('--verbose', action='store_true',
                       help='Print status every second')
    parser.add_argument('--pid', nargs=3, type=float, metavar=('P','I','D'), default=None,
                       help='Optional PID gains to send at start: --pid P I D (e.g. --pid 0.8 0.02 0.15)')
    parser.add_argument('--publish-rate', type=float, default=1.0,
                       help='Rate (Hz) at which to republish active setpoint during steps (default: 1.0)')

    args = parser.parse_args()

    # Validate inputs
    if abs(args.magnitude) > 30:
        print(f"WARNING: Large pitch magnitude ({args.magnitude}°) may cause unsafe depth changes!")
        response = input("Continue? (y/N): ")
        if response.lower() != 'y':
            sys.exit(0)

    # Initialize ROS
    rclpy.init()

    node = PitchSysIDExperiment(args)
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    # Start spinning in a separate thread
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Handle Ctrl+C gracefully
    def signal_handler(sig, frame):
        node.get_logger().warn('\n⚠️  Experiment interrupted by user!')
        if node.experiment_active:
            node.get_logger().info('Disabling pitch controller...')
            node.disable_pitch_controller()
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
            node.disable_pitch_controller()
            # Keep roll PID enabled for safety

        executor.shutdown()
        rclpy.shutdown()
        sys.exit(1)


if __name__ == '__main__':
    main()
