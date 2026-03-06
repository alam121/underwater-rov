#!/usr/bin/env python3
"""
Coordinated Turn Test Script

This script tests coordinated turns by commanding both yaw and roll simultaneously.
A coordinated turn combines yaw rotation with an appropriate bank angle (roll) to
execute smooth, efficient turns without excessive sideslip.

Usage:
    python3 coordinated_turn_test.py --turn-angle 90 --roll-angle 15 --duration 20

What it does:
    1. Enables both yaw and roll PID controllers
    2. Commands a turn (yaw change) with appropriate bank angle (roll)
    3. Monitors vehicle response and coupling effects
    4. Returns to level flight after turn completion

Theory:
    In a coordinated turn:
    - Roll angle provides centripetal force for turning
    - Yaw angle changes heading direction
    - Proper coordination minimizes sideslip and energy loss
    - Bank angle typically 10-20° for moderate turns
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

class CoordinatedTurnTest(Node):
    """
    Test coordinated turns with simultaneous yaw and roll control
    """

    def __init__(self, args):
        super().__init__('coordinated_turn_test')

        # Test parameters
        self.turn_angle = args.turn_angle  # degrees (yaw change)
        self.roll_angle = args.roll_angle  # degrees (bank angle)
        self.turn_duration = args.duration  # seconds
        self.num_turns = args.turns
        self.alternate_direction = args.alternate
        
        # PID gains (can be overridden via CLI)
        self.yaw_pid = args.yaw_pid if args.yaw_pid else (0.8, 0.02, 0.15)
        self.roll_pid = args.roll_pid if args.roll_pid else (1.2, 0.03, 0.2)

        # Publishers
        self.yaw_setpoint_pub = self.create_publisher(Float32, '/set_yaw', 10)
        self.roll_setpoint_pub = self.create_publisher(Float32, '/set_roll_angle', 10)
        self.yaw_pid_pub = self.create_publisher(Float32MultiArray, '/yaw_pid_values', 10)
        self.roll_pid_pub = self.create_publisher(Float32MultiArray, '/roll_pid_values', 10)
        self.button_mask_pub = self.create_publisher(UInt16, '/joy/buttons_mask', 10)
        self.servos_input_pub = self.create_publisher(InPacket, '/servos_input', 10)

        # Subscribers
        self.depth_sub = self.create_subscription(Float32, '/depth', self.depth_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.dvl_sub = self.create_subscription(Twist, '/dvl_velocity', self.dvl_callback, 10)
        self.pid_status_sub = self.create_subscription(PIDStatus, '/pid_status', self.pid_status_callback, 10)

        # State variables
        self.current_depth = None
        self.current_pitch = None
        self.current_roll = None
        self.current_yaw = None
        self.yaw_rate = None
        self.roll_rate = None
        self.dvl_velocity = None
        self.roll_enabled = None   # PID status from Teensy
        self.depth_enabled = None  # PID status from Teensy
        self.pitch_enabled = None  # PID status from Teensy
        self.yaw_enabled = None    # PID status from Teensy
        self.test_active = False
        self.data_lock = threading.Lock()

        self.get_logger().info('='*60)
        self.get_logger().info('COORDINATED TURN TEST')
        self.get_logger().info('='*60)
        self.get_logger().info(f'Number of turns: {self.num_turns}')
        self.get_logger().info(f'Turn angle: {self.turn_angle}°')
        self.get_logger().info(f'Bank angle: {self.roll_angle}°')
        self.get_logger().info(f'Turn duration: {self.turn_duration}s')
        self.get_logger().info(f'Alternate direction: {self.alternate_direction}')
        self.get_logger().info(f'Yaw PID: P={self.yaw_pid[0]}, I={self.yaw_pid[1]}, D={self.yaw_pid[2]}')
        self.get_logger().info(f'Roll PID: P={self.roll_pid[0]}, I={self.roll_pid[1]}, D={self.roll_pid[2]}')
        self.get_logger().info('='*60)

    def depth_callback(self, msg):
        with self.data_lock:
            try:
                self.current_depth = float(msg.data)
            except:
                self.current_depth = None

    def imu_callback(self, msg):
        """Store current attitude and angular velocity"""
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

        with self.data_lock:
            self.current_pitch = math.degrees(pitch)
            self.current_roll = math.degrees(roll)
            self.current_yaw = math.degrees(yaw)
            self.yaw_rate = math.degrees(msg.angular_velocity.z)
            self.roll_rate = math.degrees(msg.angular_velocity.x)

    def dvl_callback(self, msg):
        with self.data_lock:
            self.dvl_velocity = (msg.linear.x, msg.linear.y, msg.linear.z)

    def pid_status_callback(self, msg):
        """Store current PID status from Teensy"""
        with self.data_lock:
            self.roll_enabled = msg.roll_enabled
            self.depth_enabled = msg.depth_enabled
            self.pitch_enabled = msg.pitch_enabled
            self.yaw_enabled = msg.yaw_enabled

    def enable_controllers(self):
        """Enable both yaw and roll PID controllers"""
        # Check if already enabled
        with self.data_lock:
            if self.roll_enabled is True and self.yaw_enabled is True:
                self.get_logger().info('✓ Roll and Yaw controllers already enabled')
                return

        # Enable roll (bit 0) and yaw (bit 6)
        enable_mask = (1 << 0) | (1 << 6)

        # Send a burst of enable messages to improve chance of delivery
        self._publish_button_burst(enable_mask, rate=5, duration=2.0,
                                   label='Roll and Yaw controllers ENABLE')

        # Wait for Teensy confirmation
        self.get_logger().info('⏳ Waiting for Teensy confirmation...')
        start_time = time.time()
        while time.time() - start_time < 3.0:
            with self.data_lock:
                if self.roll_enabled is True and self.yaw_enabled is True:
                    self.get_logger().info('✓ Roll and Yaw controllers enabled (confirmed by Teensy)')
                    return
            time.sleep(0.1)

        self.get_logger().warn('⚠️  Controller enable commands sent but Teensy confirmation not received')

    def disable_controllers(self):
        """Disable both yaw and roll PID controllers"""
        # Check if already disabled
        with self.data_lock:
            if self.roll_enabled is False and self.yaw_enabled is False:
                self.get_logger().info('✓ Roll and Yaw controllers already disabled')
                return

        # Disable roll (bit 1) and yaw (bit 7)
        disable_mask = (1 << 1) | (1 << 7)

        # Send a burst of disable messages to improve chance of delivery
        self._publish_button_burst(disable_mask, rate=5, duration=2.0,
                                   label='Roll and Yaw controllers DISABLE')

        # Wait for Teensy confirmation
        self.get_logger().info('⏳ Waiting for Teensy confirmation...')
        start_time = time.time()
        while time.time() - start_time < 3.0:
            with self.data_lock:
                if self.roll_enabled is False and self.yaw_enabled is False:
                    self.get_logger().info('✓ Roll and Yaw controllers disabled (confirmed by Teensy)')
                    return
            time.sleep(0.1)

        self.get_logger().warn('⚠️  Controller disable commands sent but Teensy confirmation not received')

    def set_yaw_setpoint(self, yaw_deg):
        msg = Float32()
        msg.data = float(yaw_deg)
        self.yaw_setpoint_pub.publish(msg)

    def set_roll_setpoint(self, roll_deg):
        msg = Float32()
        msg.data = float(roll_deg)
        self.roll_setpoint_pub.publish(msg)

    def set_pid_gains(self):
        """Configure PID gains for both controllers"""
        yaw_msg = Float32MultiArray()
        yaw_msg.data = list(self.yaw_pid)
        self.yaw_pid_pub.publish(yaw_msg)
        
        roll_msg = Float32MultiArray()
        roll_msg.data = list(self.roll_pid)
        self.roll_pid_pub.publish(roll_msg)
        
        self.get_logger().info('✓ PID gains configured')
        time.sleep(0.5)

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
        """Wait for all sensors to start publishing data"""
        self.get_logger().info('⏳ Waiting for sensor data...')
        start_time = time.time()

        while (time.time() - start_time) < timeout:
            with self.data_lock:
                if all(x is not None for x in [self.current_depth, self.current_pitch, 
                                                self.current_roll, self.current_yaw, self.roll_enabled]):
                    self.get_logger().info('✓ All sensors active')
                    return True
            time.sleep(0.1)

        self.get_logger().error('✗ Timeout waiting for sensors!')
        return False

    def print_status(self):
        """Print current system status"""
        with self.data_lock:
            depth = self.current_depth or -999
            pitch = self.current_pitch or -999
            roll = self.current_roll or -999
            yaw = self.current_yaw or -999
            yaw_rate = self.yaw_rate or -999
            roll_rate = self.roll_rate or -999
            roll_pid = 'ON' if self.roll_enabled else 'OFF' if self.roll_enabled is not None else 'UNK'
            depth_pid = 'ON' if self.depth_enabled else 'OFF' if self.depth_enabled is not None else 'UNK'
            pitch_pid = 'ON' if self.pitch_enabled else 'OFF' if self.pitch_enabled is not None else 'UNK'
            yaw_pid = 'ON' if self.yaw_enabled else 'OFF' if self.yaw_enabled is not None else 'UNK'

        status = f'Yaw: {yaw:6.1f}° ({yaw_rate:+5.1f}°/s) | '
        status += f'Roll: {roll:6.1f}° ({roll_rate:+5.1f}°/s) | '
        status += f'Pitch: {pitch:5.1f}° | Depth: {depth:5.2f}m | '
        status += f'PIDs: R:{roll_pid} D:{depth_pid} P:{pitch_pid} Y:{yaw_pid}'

        if self.dvl_velocity:
            vx, vy, vz = self.dvl_velocity
            status += f' | DVL: ({vx:+.2f}, {vy:+.2f}, {vz:+.2f}) m/s'

        self.get_logger().info(status)

    def execute_coordinated_turn(self, turn_num, direction=1):
        """
        Execute a single coordinated turn
        direction: 1 for right/CW, -1 for left/CCW
        """
        dir_name = "RIGHT (CW)" if direction > 0 else "LEFT (CCW)"
        
        self.get_logger().info('\n' + '='*60)
        self.get_logger().info(f'TURN {turn_num}: {dir_name}')
        self.get_logger().info('='*60)
        
        # Get initial heading
        with self.data_lock:
            initial_yaw = self.current_yaw or 0.0
        
        # Calculate target heading
        target_yaw = initial_yaw + (direction * self.turn_angle)
        
        # Normalize to [-180, 180]
        while target_yaw > 180:
            target_yaw -= 360
        while target_yaw < -180:
            target_yaw += 360
        
        # Calculate bank angle (roll in turn direction)
        bank_angle = direction * self.roll_angle
        
        self.get_logger().info(f'Initial heading: {initial_yaw:.1f}°')
        self.get_logger().info(f'Target heading: {target_yaw:.1f}°')
        self.get_logger().info(f'Bank angle: {bank_angle:+.1f}°')
        
        # Command the turn: roll first, then yaw
        self.get_logger().info('→ Entering turn (banking)...')
        self.set_roll_setpoint(bank_angle)
        time.sleep(1.0)  # Allow roll to establish
        
        self.get_logger().info('→ Commanding yaw change...')
        self.set_yaw_setpoint(target_yaw)
        
        # Monitor the turn
        start_time = time.time()
        max_yaw_rate = 0.0
        max_roll_angle = 0.0
        
        while (time.time() - start_time) < self.turn_duration:
            time.sleep(1.0)
            
            with self.data_lock:
                if self.yaw_rate:
                    max_yaw_rate = max(max_yaw_rate, abs(self.yaw_rate))
                if self.current_roll:
                    max_roll_angle = max(max_roll_angle, abs(self.current_roll))
            
            elapsed = time.time() - start_time
            if elapsed % 3 < 1.0:  # Print every 3 seconds
                self.get_logger().info(f'  [{elapsed:.1f}s/{self.turn_duration}s]')
                self.print_status()
        
        self.get_logger().info(f'  Max yaw rate: {max_yaw_rate:.2f}°/s')
        self.get_logger().info(f'  Max roll angle: {max_roll_angle:.2f}°')
        
        # Level off
        self.get_logger().info('→ Leveling off...')
        self.set_roll_setpoint(0.0)
        time.sleep(2.0)
        
        self.print_status()
        return target_yaw

    def run_test(self):
        """Main test loop"""
        
        if not self.wait_for_sensors():
            return False
        
        self.print_status()
        
        # Configure PID gains
        self.get_logger().info('\n📋 Configuring PID gains...')
        self.set_pid_gains()
        
        # Enable controllers
        self.get_logger().info('\n🚀 Enabling controllers...')
        self.enable_controllers()
        time.sleep(1.0)
        
        # Set initial level attitude
        with self.data_lock:
            initial_yaw = self.current_yaw or 0.0
        
        self.set_yaw_setpoint(initial_yaw)
        self.set_roll_setpoint(0.0)
        time.sleep(2.0)
        
        self.test_active = True
        
        # Execute turns
        current_yaw = initial_yaw
        for turn_num in range(1, self.num_turns + 1):
            # Determine direction
            if self.alternate_direction:
                direction = 1 if (turn_num % 2) == 1 else -1
            else:
                direction = 1  # Always turn right
            
            current_yaw = self.execute_coordinated_turn(turn_num, direction)
            
            # Pause between turns
            if turn_num < self.num_turns:
                self.get_logger().info('⏸️  Pausing 5s before next turn...')
                time.sleep(5.0)
        
        # Return to initial heading and level
        self.get_logger().info('\n' + '='*60)
        self.get_logger().info('TEST COMPLETE - Returning to initial state')
        self.get_logger().info('='*60)
        self.set_yaw_setpoint(initial_yaw)
        self.set_roll_setpoint(0.0)
        time.sleep(5.0)
        
        # Disable controllers
        self.disable_controllers()
        
        self.test_active = False
        self.get_logger().info('✓ Test finished successfully!')
        self.print_status()
        
        return True


def main():
    parser = argparse.ArgumentParser(
        description='Test coordinated turns with yaw and roll control',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Single 90° right turn with 15° bank
  python3 coordinated_turn_test.py

  # Four alternating 60° turns with 12° bank, 15s each
  python3 coordinated_turn_test.py --turns 4 --turn-angle 60 --roll-angle 12 --duration 15 --alternate

  # Custom PID gains
  python3 coordinated_turn_test.py --yaw-pid 0.8 0.02 0.15 --roll-pid 1.2 0.03 0.2

NOTE: Start ROS bag recording BEFORE running:
  ros2 bag record -a -o coordinated_turn_YYYYMMDD_HHMMSS
        """)

    parser.add_argument('--turns', type=int, default=1,
                       help='Number of turns to execute (default: 1)')
    parser.add_argument('--turn-angle', type=float, default=90.0,
                       help='Yaw change per turn in degrees (default: 90)')
    parser.add_argument('--roll-angle', type=float, default=15.0,
                       help='Bank angle during turn in degrees (default: 15)')
    parser.add_argument('--duration', type=float, default=20.0,
                       help='Duration of each turn in seconds (default: 20)')
    parser.add_argument('--alternate', action='store_true',
                       help='Alternate turn direction (left/right)')
    parser.add_argument('--yaw-pid', nargs=3, type=float, metavar=('P','I','D'),
                       help='Yaw PID gains (default: 0.8 0.02 0.15)')
    parser.add_argument('--roll-pid', nargs=3, type=float, metavar=('P','I','D'),
                       help='Roll PID gains (default: 1.2 0.03 0.2)')

    args = parser.parse_args()

    # Validate
    if abs(args.turn_angle) > 180:
        print(f"ERROR: Turn angle must be ≤180°, got {args.turn_angle}°")
        sys.exit(1)
    
    if abs(args.roll_angle) > 45:
        print(f"WARNING: Large bank angle ({args.roll_angle}°) may be unsafe!")
        response = input("Continue? (y/N): ")
        if response.lower() != 'y':
            sys.exit(0)

    # Initialize ROS
    rclpy.init()

    node = CoordinatedTurnTest(args)
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    # Start spinning
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Handle Ctrl+C
    def signal_handler(sig, frame):
        node.get_logger().warn('\n⚠️  Test interrupted by user!')
        if node.test_active:
            node.get_logger().info('Returning to level flight...')
            node.set_yaw_setpoint(0.0)
            node.set_roll_setpoint(0.0)
            time.sleep(1.0)
            node.disable_controllers()
        executor.shutdown()
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)

    try:
        success = node.run_test()
        time.sleep(2.0)
        executor.shutdown()
        rclpy.shutdown()
        sys.exit(0 if success else 1)

    except Exception as e:
        node.get_logger().error(f'Test failed: {e}')
        import traceback
        traceback.print_exc()

        if node.test_active:
            node.set_yaw_setpoint(0.0)
            node.set_roll_setpoint(0.0)
            time.sleep(1.0)
            node.disable_controllers()

        executor.shutdown()
        rclpy.shutdown()
        sys.exit(1)


if __name__ == '__main__':
    main()
