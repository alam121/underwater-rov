#!/usr/bin/env python3
"""
Full System PID Controller Experiment Script

This script runs a comprehensive controller experiment that:
- Activates ALL PID controllers (depth, pitch, roll) simultaneously
- Accepts depth setpoint(s) and PID gains for all controllers as arguments
- Provides real-time tracking and monitoring
- Records all sensor data to ROS bag (started by wrapper script)

Usage:
    python3 sysid_full_controller.py --depth 3.0 --depth-pid 0.5 0.05 0.1 \
                                     --pitch-pid 0.8 0.02 0.15 --roll-pid 1.2 0.03 0.2

What it does:
    1. Configures PID gains for depth, pitch, and roll controllers
    2. Enables all three controllers simultaneously
    3. Commands the vehicle to specific depth setpoints
    4. Maintains pitch and roll at commanded angles (default: 0°)
    5. Monitors all states in real-time with comprehensive status display
    6. Safely disables all controllers on completion or interruption

Theory:
    This is a MIMO (Multiple Input Multiple Output) system identification experiment.
    We're testing the coupled dynamics between:
        - Depth control (vertical position)
        - Pitch control (nose up/down angle)
        - Roll control (tilt left/right angle)

    Real-world effects:
        - Pitch angle affects depth rate (nose down → sink, nose up → rise)
        - Roll angle causes lateral motion
        - Depth changes affect pitch trim
        - All three interact through vehicle dynamics and thruster coupling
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
from datetime import datetime

class FullControllerExperiment(Node):
    """
    Comprehensive multi-axis controller experiment for ROV system identification
    """

    def __init__(self, args):
        super().__init__('full_controller_experiment')

        # Experiment parameters
        self.depth_setpoints = args.depth  # Can be single value or list
        self.duration_per_setpoint = args.duration
        self.target_pitch = args.pitch
        self.target_roll = args.roll
        self.verbose = args.verbose

        # PID gains for each controller
        self.depth_pid_gains = tuple(args.depth_pid) if args.depth_pid else (0.5, 0.05, 0.1)
        self.pitch_pid_gains = tuple(args.pitch_pid) if args.pitch_pid else (0.8, 0.02, 0.15)
        self.roll_pid_gains = tuple(args.roll_pid) if args.roll_pid else (1.2, 0.03, 0.2)

        # Publishers - Setpoints
        self.depth_setpoint_pub = self.create_publisher(Float32, '/set_depth', 10)
        self.pitch_setpoint_pub = self.create_publisher(Float32, '/set_pitch', 10)
        self.roll_setpoint_pub = self.create_publisher(Float32, '/set_roll_angle', 10)

        # Publishers - PID gains
        self.depth_pid_pub = self.create_publisher(Float32MultiArray, '/depth_pid_values', 10)
        self.pitch_pid_pub = self.create_publisher(Float32MultiArray, '/pitch_pid_values', 10)
        self.roll_pid_pub = self.create_publisher(Float32MultiArray, '/roll_pid_values', 10)

        # Publishers - Controller enable/disable
        self.button_mask_pub = self.create_publisher(UInt16, '/joy/buttons_mask', 10)
        self.servos_input_pub = self.create_publisher(InPacket, '/servos_input', 10)

        # Subscribers for monitoring
    # Depth topic: batman_interface publishes std_msgs/Float32 on '/depth'
    # but keep compatibility with older batman_msgs/Depth (has .depth field)
        self.depth_sub = self.create_subscription(Float32, '/depth', self.depth_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.dvl_sub = self.create_subscription(Twist, '/dvl_velocity', self.dvl_callback, 10)
        self.desired_pitch_sub = self.create_subscription(Float32, '/desired_pitch',
                                                          self.desired_pitch_callback, 10)
        self.pid_status_sub = self.create_subscription(PIDStatus, '/pid_status', self.pid_status_callback, 10)

        # State variables
        self.current_depth = None
        self.current_pitch = None
        self.current_roll = None
        self.current_yaw = None
        self.pitch_rate = None
        self.roll_rate = None
        self.yaw_rate = None
        self.desired_pitch = None
        self.dvl_velocity = None
        self.roll_enabled = None   # PID status from Teensy
        self.depth_enabled = None  # PID status from Teensy
        self.pitch_enabled = None  # PID status from Teensy
        self.yaw_enabled = None    # PID status from Teensy
        self.experiment_active = False
        self.data_lock = threading.Lock()

        # Statistics tracking
        self.depth_error_sum = 0.0
        self.pitch_error_sum = 0.0
        self.roll_error_sum = 0.0
        self.sample_count = 0

        self.print_header()

    def print_header(self):
        """Print experiment configuration"""
        self.get_logger().info('='*80)
        self.get_logger().info('         FULL SYSTEM PID CONTROLLER EXPERIMENT')
        self.get_logger().info('='*80)
        self.get_logger().info('')
        self.get_logger().info('EXPERIMENT CONFIGURATION:')
        self.get_logger().info(f'  Depth setpoints: {self.depth_setpoints} meters')
        self.get_logger().info(f'  Duration per setpoint: {self.duration_per_setpoint} seconds')
        self.get_logger().info(f'  Target pitch: {self.target_pitch}°')
        self.get_logger().info(f'  Target roll: {self.target_roll}°')
        self.get_logger().info('')
        self.get_logger().info('PID GAINS:')
        self.get_logger().info(f'  Depth PID: P={self.depth_pid_gains[0]:.4f}, '
                              f'I={self.depth_pid_gains[1]:.4f}, D={self.depth_pid_gains[2]:.4f}')
        self.get_logger().info(f'  Pitch PID: P={self.pitch_pid_gains[0]:.4f}, '
                              f'I={self.pitch_pid_gains[1]:.4f}, D={self.pitch_pid_gains[2]:.4f}')
        self.get_logger().info(f'  Roll PID:  P={self.roll_pid_gains[0]:.4f}, '
                              f'I={self.roll_pid_gains[1]:.4f}, D={self.roll_pid_gains[2]:.4f}')
        self.get_logger().info('='*80)

    def depth_callback(self, msg):
        """Store current depth measurement"""
        # Accept either std_msgs/Float32 (msg.data) or an object with msg.depth
        with self.data_lock:
            if hasattr(msg, 'data'):
                # std_msgs/Float32
                self.current_depth = msg.data
            elif hasattr(msg, 'depth'):
                # batman_msgs/Depth-like
                self.current_depth = msg.depth
            else:
                # Unknown message shape
                try:
                    # attempt to coerce to float
                    self.current_depth = float(msg)
                except Exception:
                    self.get_logger().warning('Received unknown depth message type')
                    self.current_depth = None

    def imu_callback(self, msg):
        """Store current attitude and angular velocities"""
        q = msg.orientation

        # Convert quaternion to Euler angles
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

        # Angular velocities (body frame)
        roll_rate_rad = msg.angular_velocity.x
        pitch_rate_rad = msg.angular_velocity.y
        yaw_rate_rad = msg.angular_velocity.z

        with self.data_lock:
            self.current_pitch = math.degrees(pitch)
            self.current_roll = math.degrees(roll)
            self.current_yaw = math.degrees(yaw)
            self.pitch_rate = math.degrees(pitch_rate_rad)
            self.roll_rate = math.degrees(roll_rate_rad)
            self.yaw_rate = math.degrees(yaw_rate_rad)

    def dvl_callback(self, msg):
        """Store DVL velocity"""
        with self.data_lock:
            self.dvl_velocity = (msg.linear.x, msg.linear.y, msg.linear.z)

    def desired_pitch_callback(self, msg):
        """Store desired pitch from PID controller"""
        with self.data_lock:
            self.desired_pitch = msg.data

    def pid_status_callback(self, msg):
        """Store current PID status from Teensy"""
        with self.data_lock:
            self.roll_enabled = msg.roll_enabled
            self.depth_enabled = msg.depth_enabled
            self.pitch_enabled = msg.pitch_enabled
            self.yaw_enabled = msg.yaw_enabled

    def enable_all_controllers(self):
        """Enable depth, pitch, and roll controllers simultaneously"""
        self.get_logger().info('')
        self.get_logger().info('🎮 Enabling all PID controllers...')

        # Check if already enabled
        with self.data_lock:
            if (self.roll_enabled is True and
                self.depth_enabled is True and
                self.pitch_enabled is True):
                self.get_logger().info('✓ All controllers already enabled')
                return

        # Button masks from packet.h:
        # Bit 0 = Roll Enable, Bit 2 = Depth Enable, Bit 4 = Pitch Enable
        enable_mask = (1 << 0) | (1 << 2) | (1 << 4)

        # Send a burst of enable messages to improve chance of delivery
        self._publish_button_burst(enable_mask, rate=5, duration=2.0,
                                   label='All controllers ENABLE')

        # Wait for Teensy confirmation
        self.get_logger().info('⏳ Waiting for Teensy confirmation...')
        start_time = time.time()
        while time.time() - start_time < 3.0:
            with self.data_lock:
                if (self.roll_enabled is True and
                    self.depth_enabled is True and
                    self.pitch_enabled is True):
                    self.get_logger().info('✓ All controllers enabled (confirmed by Teensy)')
                    return
            time.sleep(0.1)

        self.get_logger().warn('⚠️  Controller enable commands sent but Teensy confirmation not received')

    def disable_all_controllers(self):
        """Disable depth, pitch, and roll controllers simultaneously"""
        self.get_logger().info('')
        self.get_logger().info('🛑 Disabling all PID controllers...')

        # Check if already disabled
        with self.data_lock:
            if (self.roll_enabled is False and
                self.depth_enabled is False and
                self.pitch_enabled is False):
                self.get_logger().info('✓ All controllers already disabled')
                return

        # Button masks from packet.h:
        # Bit 1 = Roll Disable, Bit 3 = Depth Disable, Bit 5 = Pitch Disable
        disable_mask = (1 << 1) | (1 << 3) | (1 << 5)

        # Send a burst of disable messages to improve chance of delivery
        self._publish_button_burst(disable_mask, rate=5, duration=2.0,
                                   label='All controllers DISABLE')

        # Wait for Teensy confirmation
        self.get_logger().info('⏳ Waiting for Teensy confirmation...')
        start_time = time.time()
        while time.time() - start_time < 3.0:
            with self.data_lock:
                if (self.roll_enabled is False and
                    self.depth_enabled is False and
                    self.pitch_enabled is False):
                    self.get_logger().info('✓ All controllers disabled (confirmed by Teensy)')
                    return
            time.sleep(0.1)

        self.get_logger().warn('⚠️  Controller disable commands sent but Teensy confirmation not received')

    def set_all_pid_gains(self):
        """Configure PID gains for all controllers"""
        self.get_logger().info('')
        self.get_logger().info('⚙️  Configuring PID gains...')

        # Depth PID
        msg = Float32MultiArray()
        msg.data = list(self.depth_pid_gains)
        self.depth_pid_pub.publish(msg)
        self.get_logger().info(f'  → Depth PID: P={self.depth_pid_gains[0]:.4f}, '
                              f'I={self.depth_pid_gains[1]:.4f}, D={self.depth_pid_gains[2]:.4f}')

        # Pitch PID
        msg = Float32MultiArray()
        msg.data = list(self.pitch_pid_gains)
        self.pitch_pid_pub.publish(msg)
        self.get_logger().info(f'  → Pitch PID: P={self.pitch_pid_gains[0]:.4f}, '
                              f'I={self.pitch_pid_gains[1]:.4f}, D={self.pitch_pid_gains[2]:.4f}')

        # Roll PID
        msg = Float32MultiArray()
        msg.data = list(self.roll_pid_gains)
        self.roll_pid_pub.publish(msg)
        self.get_logger().info(f'  → Roll PID:  P={self.roll_pid_gains[0]:.4f}, '
                              f'I={self.roll_pid_gains[1]:.4f}, D={self.roll_pid_gains[2]:.4f}')

        time.sleep(0.5)

    def set_all_setpoints(self, depth, pitch=None, roll=None):
        """Set setpoints for all controllers"""
        if pitch is None:
            pitch = self.target_pitch
        if roll is None:
            roll = self.target_roll

        # Depth setpoint
        msg = Float32()
        msg.data = float(depth)
        self.depth_setpoint_pub.publish(msg)

        # Pitch setpoint
        msg = Float32()
        msg.data = float(pitch)
        self.pitch_setpoint_pub.publish(msg)

        # Roll setpoint
        msg = Float32()
        msg.data = float(roll)
        self.roll_setpoint_pub.publish(msg)

        self.get_logger().info(f'  → Setpoints: Depth={depth:.2f}m, '
                              f'Pitch={pitch:.1f}°, Roll={roll:.1f}°')

    def _publish_button_burst(self, value, rate=5, duration=2.0, label=None):
        """Publish the same button-mask value repeatedly (burst).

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

    def wait_for_sensors(self, timeout=10.0):
        """Wait for all sensors to start publishing"""
        self.get_logger().info('')
        self.get_logger().info('⏳ Waiting for sensor data...')
        start_time = time.time()

        while (time.time() - start_time) < timeout:
            with self.data_lock:
                if (self.current_depth is not None and
                    self.current_pitch is not None and
                    self.current_roll is not None and
                    self.roll_enabled is not None):
                    self.get_logger().info('  ✓ All sensors active')
                    return True
            time.sleep(0.1)

        self.get_logger().error('  ✗ Timeout waiting for sensors!')
        return False

    def print_status(self, target_depth=None):
        """Print comprehensive system status"""
        with self.data_lock:
            depth = self.current_depth if self.current_depth is not None else float('nan')
            pitch = self.current_pitch if self.current_pitch is not None else float('nan')
            roll = self.current_roll if self.current_roll is not None else float('nan')
            yaw = self.current_yaw if self.current_yaw is not None else float('nan')
            pitch_rate = self.pitch_rate if self.pitch_rate is not None else float('nan')
            roll_rate = self.roll_rate if self.roll_rate is not None else float('nan')
            yaw_rate = self.yaw_rate if self.yaw_rate is not None else float('nan')

        # Compute errors
        depth_error = depth - target_depth if target_depth is not None else 0.0
        pitch_error = pitch - self.target_pitch
        roll_error = roll - self.target_roll

        # Update statistics
        if not math.isnan(depth_error) and not math.isnan(pitch_error) and not math.isnan(roll_error):
            self.depth_error_sum += abs(depth_error)
            self.pitch_error_sum += abs(pitch_error)
            self.roll_error_sum += abs(roll_error)
            self.sample_count += 1

        # Build status string
        status = '  '
        status += f'Depth: {depth:6.2f}m (err: {depth_error:+6.3f}m) | '
        status += f'Pitch: {pitch:6.1f}° ({pitch_rate:+5.1f}°/s, err: {pitch_error:+5.1f}°) | '
        status += f'Roll: {roll:6.1f}° ({roll_rate:+5.1f}°/s, err: {roll_error:+5.1f}°)'

        # Add PID status
        roll_pid = 'ON' if self.roll_enabled else 'OFF' if self.roll_enabled is not None else 'UNK'
        depth_pid = 'ON' if self.depth_enabled else 'OFF' if self.depth_enabled is not None else 'UNK'
        pitch_pid = 'ON' if self.pitch_enabled else 'OFF' if self.pitch_enabled is not None else 'UNK'
        yaw_pid = 'ON' if self.yaw_enabled else 'OFF' if self.yaw_enabled is not None else 'UNK'
        status += f' | PIDs: R:{roll_pid} D:{depth_pid} P:{pitch_pid} Y:{yaw_pid}'

        self.get_logger().info(status)

        if self.verbose and self.dvl_velocity is not None:
            vx, vy, vz = self.dvl_velocity
            dvl_status = f'  DVL: vx={vx:+.2f}, vy={vy:+.2f}, vz={vz:+.2f} m/s | Yaw: {yaw:6.1f}° ({yaw_rate:+5.1f}°/s)'
            self.get_logger().info(dvl_status)

    def print_statistics(self):
        """Print accumulated error statistics"""
        if self.sample_count > 0:
            avg_depth_error = self.depth_error_sum / self.sample_count
            avg_pitch_error = self.pitch_error_sum / self.sample_count
            avg_roll_error = self.roll_error_sum / self.sample_count

            self.get_logger().info('')
            self.get_logger().info('📊 EXPERIMENT STATISTICS:')
            self.get_logger().info(f'  Average depth error: {avg_depth_error:.4f} m')
            self.get_logger().info(f'  Average pitch error: {avg_pitch_error:.3f}°')
            self.get_logger().info(f'  Average roll error:  {avg_roll_error:.3f}°')
            self.get_logger().info(f'  Total samples: {self.sample_count}')

    def run_experiment(self):
        """Main experiment execution"""

        # Wait for sensors
        if not self.wait_for_sensors():
            return False

        # Show initial state
        self.get_logger().info('')
        self.get_logger().info('📍 Initial vehicle state:')
        self.print_status()

        # Configure PID gains
        self.set_all_pid_gains()
        time.sleep(0.5)

        # Enable all controllers
        self.enable_all_controllers()
        time.sleep(0.5)

        # Set initial attitude setpoints (will maintain these throughout)
        self.get_logger().info('')
        self.get_logger().info('🎯 Setting attitude targets...')
        self.get_logger().info(f'  Target pitch: {self.target_pitch}°')
        self.get_logger().info(f'  Target roll: {self.target_roll}°')

        self.experiment_active = True

        # Run through each depth setpoint
        for idx, target_depth in enumerate(self.depth_setpoints):
            self.get_logger().info('')
            self.get_logger().info('='*80)
            self.get_logger().info(f'  DEPTH SETPOINT {idx + 1} of {len(self.depth_setpoints)}: {target_depth:.2f}m')
            self.get_logger().info('='*80)

            # Command all setpoints
            self.set_all_setpoints(depth=target_depth)

            # Monitor for duration
            start_time = time.time()
            update_interval = 1.0 if self.verbose else 2.0

            while (time.time() - start_time) < self.duration_per_setpoint:
                time.sleep(update_interval)
                elapsed = time.time() - start_time

                self.get_logger().info(f'  [{elapsed:.1f}s / {self.duration_per_setpoint:.1f}s]')
                self.print_status(target_depth=target_depth)

            # Brief pause between setpoints if not last one
            if idx < len(self.depth_setpoints) - 1:
                self.get_logger().info('')
                self.get_logger().info('  ⏸️  Pausing 3s before next setpoint...')
                time.sleep(3.0)

        # Experiment complete
        self.get_logger().info('')
        self.get_logger().info('='*80)
        self.get_logger().info('  EXPERIMENT COMPLETE')
        self.get_logger().info('='*80)

        # Print statistics
        self.print_statistics()

        # Return to safe state
        self.get_logger().info('')
        self.get_logger().info('🏁 Returning to safe state...')
        if len(self.depth_setpoints) > 0:
            self.set_all_setpoints(depth=self.depth_setpoints[0], pitch=0.0, roll=0.0)
        time.sleep(3.0)

        # Disable all controllers
        self.disable_all_controllers()

        self.experiment_active = False
        self.get_logger().info('')
        self.get_logger().info('✓ Experiment finished successfully!')

        return True


def main():
    parser = argparse.ArgumentParser(
        description='Full-system PID controller experiment with all axes',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Single depth setpoint with default PID gains
  python3 sysid_full_controller.py --depth 3.0

  # Multiple depth setpoints with custom duration
  python3 sysid_full_controller.py --depth 2.0 3.0 4.0 --duration 30

  # Full custom configuration
  python3 sysid_full_controller.py --depth 2.5 3.5 \\
      --depth-pid 0.6 0.06 0.12 \\
      --pitch-pid 0.9 0.03 0.18 \\
      --roll-pid 1.3 0.04 0.25 \\
      --pitch 5.0 --roll 0.0 --duration 40 --verbose

  # Testing depth hold with non-zero pitch (climbing/diving attitude)
  python3 sysid_full_controller.py --depth 3.0 --pitch 10.0 --duration 60

Usage with run_sysid_experiment.sh:
  ./run_sysid_experiment.sh full --depth 2.0 3.0 --depth-pid 0.5 0.05 0.1

NOTE: This experiment should be run via run_sysid_experiment.sh for automatic
ROS bag recording. The bag will capture all sensor data for post-analysis.
        """)

    parser.add_argument('--depth', nargs='+', type=float, required=True,
                       help='Depth setpoint(s) in meters. Can specify multiple values.')
    parser.add_argument('--duration', type=float, default=30.0,
                       help='Duration at each depth setpoint in seconds (default: 30)')
    parser.add_argument('--pitch', type=float, default=0.0,
                       help='Target pitch angle in degrees (default: 0.0)')
    parser.add_argument('--roll', type=float, default=0.0,
                       help='Target roll angle in degrees (default: 0.0)')

    # PID gain arguments
    parser.add_argument('--depth-pid', nargs=3, type=float, metavar=('P', 'I', 'D'),
                       help='Depth PID gains (default: 0.5 0.05 0.1)')
    parser.add_argument('--pitch-pid', nargs=3, type=float, metavar=('P', 'I', 'D'),
                       help='Pitch PID gains (default: 0.8 0.02 0.15)')
    parser.add_argument('--roll-pid', nargs=3, type=float, metavar=('P', 'I', 'D'),
                       help='Roll PID gains (default: 1.2 0.03 0.2)')

    parser.add_argument('--verbose', action='store_true',
                       help='Print detailed status including DVL and yaw')

    args = parser.parse_args()

    # Validate inputs
    if any(d < 0 for d in args.depth):
        print("ERROR: Depth values must be positive!")
        sys.exit(1)

    if abs(args.pitch) > 30:
        print(f"WARNING: Large pitch angle ({args.pitch}°) may cause rapid depth changes!")
        response = input("Continue? (y/N): ")
        if response.lower() != 'y':
            sys.exit(0)

    if abs(args.roll) > 45:
        print(f"WARNING: Large roll angle ({args.roll}°) may be unsafe!")
        response = input("Continue? (y/N): ")
        if response.lower() != 'y':
            sys.exit(0)

    # Initialize ROS
    rclpy.init()

    node = FullControllerExperiment(args)
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    # Start spinning in separate thread
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Handle Ctrl+C gracefully
    def signal_handler(sig, frame):
        node.get_logger().warn('')
        node.get_logger().warn('⚠️  Experiment interrupted by user!')
        if node.experiment_active:
            node.get_logger().info('Emergency: disabling all controllers...')
            node.set_all_setpoints(depth=2.0, pitch=0.0, roll=0.0)
            time.sleep(1.0)
            node.disable_all_controllers()
        node.get_logger().info('Shutting down...')
        executor.shutdown()
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)

    try:
        # Run the experiment
        success = node.run_experiment()

        # Wait before shutting down
        time.sleep(2.0)

        # Shutdown
        executor.shutdown()
        rclpy.shutdown()

        sys.exit(0 if success else 1)

    except Exception as e:
        node.get_logger().error(f'Experiment failed: {e}')
        import traceback
        traceback.print_exc()

        if node.experiment_active:
            node.get_logger().info('Emergency cleanup...')
            node.set_all_setpoints(depth=2.0, pitch=0.0, roll=0.0)
            time.sleep(1.0)
            node.disable_all_controllers()

        executor.shutdown()
        rclpy.shutdown()
        sys.exit(1)


if __name__ == '__main__':
    main()
