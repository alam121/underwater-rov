#!/usr/bin/env python3
"""
LQR System Identification Data Collection Script for Towed Underwater Vehicle

This script collects input-output data for identifying the A and B matrices
of your TOWED underwater vehicle's linearized dynamics model. This data can 
then be fed into MATLAB's System Identification Toolbox to extract the 
state-space model.

IMPORTANT: TOWED VEHICLE DYNAMICS
    Your vehicle is TOWED by a surface boat - it has NO surge (forward) thrust.
    Forward velocity is provided by towing and is an EXOGENOUS INPUT, not a 
    controllable state. The surface boat speed determines your nominal operating point.

System Model:
    ẋ = Ax + Bu + E*v_surge
    where:
        x = [sway, heave, roll, pitch, yaw]ᵀ (5 controllable states)
        u = [roll_cmd, pitch_cmd, yaw_cmd]ᵀ (3 control inputs)
        v_surge = towing speed (exogenous input from surface boat)
        E = disturbance/coupling matrix (surge speed affects other dynamics)
    
    Note: Surge velocity appears as a measured signal and affects cross-coupling
    terms (e.g., yaw rate creates sway due to forward motion), but is NOT 
    directly controllable.

Usage:
    python3 sysid_lqr_data_collection.py --experiment chirp --duration 120 \\
        --freq-range 0.1 5.0 --nominal-speed 1.5

What it does:
    1. DISABLES all PID controllers (open-loop experiment)
    2. Sends excitation signals (chirp, step, multisine) to actuators
    3. Logs high-rate (200Hz) sensor data (IMU states, DVL velocities) and commands
    4. Records the towing speed (surge velocity from DVL)
    5. Saves data in MATLAB-compatible format (.mat file)

Experiment Types:
    - chirp: Sine wave with frequency sweeping from f_min to f_max
    - multisine: Sum of multiple sine waves at different frequencies
    - step: Step inputs to each actuator sequentially
    - prbs: Pseudo-Random Binary Sequence (good for nonlinear systems)

Theory - Towed Vehicle Linearization:
    For LQR design on a towed vehicle, you linearize around the TOWING SPEED.
    The operating point is: constant forward speed (from boat), zero lateral/
    vertical velocities, and level attitude.
    
    Key differences from self-propelled ROV:
    1. NO surge control - forward speed set by surface boat
    2. Nominal speed = surface boat's constant towing speed
    3. Control surfaces (servos) provide sway/heave forces and roll/pitch/yaw moments
    4. Cross-coupling: forward speed affects lift/drag → impacts pitch, yaw → sway
    
    This script will:
    1. Record the towing speed from DVL (should be approximately constant)
    2. Perturb roll/pitch/yaw commands with excitation signals
    3. Record how the 5 controllable states respond
    4. Save time-synchronized input/output data INCLUDING surge velocity
    
    In MATLAB, you'll use:
        % Load data and note surge velocity (exogenous input)
        sys = ssest(data, 5)  % Estimate 5-state model (no surge state)
        [A, B, C, D] = ssdata(sys)
        % Consider surge velocity effects in disturbance/coupling analysis
"""

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Float32, UInt16
from sensor_msgs.msg import Imu, Joy
from geometry_msgs.msg import Twist
from batman_msgs.msg import InPacket, PIDStatus
import argparse
import time
import sys
import signal
import threading
import math
import numpy as np
from scipy import signal as scipy_signal
from datetime import datetime
import os
import subprocess
import shutil

class LQRSysIDExperiment(Node):
    """
    System identification experiment for LQR controller design
    """

    def __init__(self, args):
        super().__init__('lqr_sysid_experiment')

        # Experiment parameters
        self.experiment_type = args.experiment
        self.duration = args.duration
        self.freq_min = args.freq_range[0]
        self.freq_max = args.freq_range[1]
        self.amplitude = args.amplitude
        self.actuator_channels = args.actuators  # Which actuators to excite
        self.sampling_rate = args.sample_rate  # Hz
        self.nominal_speed = args.nominal_speed  # m/s (operating point)
        self.output_dir = args.output_dir
        self.bag_name = args.bag_name  # Optional custom bag name
        
        # NEW: Dive parameters for stable underwater dynamics
        self.dive_depth = args.dive_depth  # Target depth for experiment (must be > 0)
        self.dive_timeout = args.dive_timeout  # Max time to wait for dive completion
        self.stability_timeout = args.stability_timeout  # Time to wait for stability after dive
        
        # Create output directory if needed
        os.makedirs(self.output_dir, exist_ok=True)
        
        # ROS bag recording
        self.bag_process = None
        self.bag_dir = None
        
        # Publishers
        # Your vehicle uses servo motors controlled via sensor_msgs/Joy on /joy
        # The batman_interface converts Joy axes to UDP InPacket for firmware
        # Axes mapping: axes[0]=yaw, axes[1]=pitch, axes[3]=roll
        self.joy_pub = self.create_publisher(Joy, '/joy', 10)
        self.button_mask_pub = self.create_publisher(UInt16, '/joy/buttons_mask', 10)
        self.depth_setpoint_pub = self.create_publisher(Float32, '/set_depth', 10)
        self.servos_input_pub = self.create_publisher(InPacket, '/servos_input', 10)

        # Subscribers for state measurements
        self.depth_sub = self.create_subscription(Float32, '/depth', self.depth_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.dvl_sub = self.create_subscription(Twist, '/dvl_velocity', self.dvl_callback, 10)
        self.pid_status_sub = self.create_subscription(PIDStatus, '/pid_status', self.pid_status_callback, 10)

        # State variables (6-state vector)
        self.current_depth = None
        self.current_pitch = None  # degrees
        self.current_roll = None   # degrees
        self.current_yaw = None    # degrees
        self.pitch_rate = None     # deg/s
        self.roll_rate = None      # deg/s
        self.yaw_rate = None       # deg/s
        self.dvl_velocity = None   # (vx, vy, vz)
        self.current_speed = None  # surge speed for stability checking
        self.roll_enabled = None   # PID status from Teensy
        self.depth_enabled = None  # PID status from Teensy
        self.pitch_enabled = None  # PID status from Teensy
        self.yaw_enabled = None    # PID status from Teensy
        
        self.experiment_active = False
        self.data_lock = threading.Lock()

        # Data logging arrays
        self.time_data = []
        self.state_data = []  # Will store 6-element state vectors
        self.input_data = []  # Will store 4-element input vectors
        
        # Signal generation
        self.signal_generator = None
        self.start_time = None

        self.get_logger().info('='*80)
        self.get_logger().info('LQR SYSTEM IDENTIFICATION DATA COLLECTION')
        self.get_logger().info('='*80)
        self.get_logger().info(f'Experiment type: {self.experiment_type}')
        self.get_logger().info(f'Duration: {self.duration} seconds')
        self.get_logger().info(f'Frequency range: {self.freq_min} - {self.freq_max} Hz')
        self.get_logger().info(f'Amplitude: {self.amplitude}')
        self.get_logger().info(f'Actuators to excite: {self.actuator_channels}')
        self.get_logger().info(f'Sampling rate: {self.sampling_rate} Hz')
        self.get_logger().info(f'Nominal speed: {self.nominal_speed} m/s')
        self.get_logger().info('='*80)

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
        """Store DVL velocity (surge, sway, heave rates)"""
        with self.data_lock:
            self.dvl_velocity = (msg.linear.x, msg.linear.y, msg.linear.z)
            # Extract surge speed for stability checking
            self.current_speed = msg.linear.x

    def pid_status_callback(self, msg):
        """Store current PID status from Teensy"""
        with self.data_lock:
            self.roll_enabled = msg.roll_enabled
            self.depth_enabled = msg.depth_enabled
            self.pitch_enabled = msg.pitch_enabled
            self.yaw_enabled = msg.yaw_enabled

    def dive_to_depth(self, target_depth):
        """Dive to target depth using depth PID controller."""
        self.get_logger().info(f'Starting dive to depth {target_depth}m')
        
        # Enable depth PID (bit 3) and keep roll PID enabled for stability (bit 0)
        depth_enable_mask = 0b00000001 | 0b00001000  # roll enable (bit 0) + depth enable (bit 3)
        self.publish_button_mask(depth_enable_mask)
        
        # Set target depth
        depth_msg = Float32()
        depth_msg.data = target_depth
        self.depth_setpoint_pub.publish(depth_msg)
        
        # Wait for dive completion with timeout
        start_time = self.get_clock().now()
        dive_complete = False
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < self.dive_timeout:
            if self.current_depth is not None:
                depth_error = abs(self.current_depth - target_depth)
                if depth_error < 0.1:  # Within 10cm of target
                    dive_complete = True
                    break
            rclpy.spin_once(self, timeout_sec=0.1)
        
        if not dive_complete:
            self.get_logger().warn(f'Dive to {target_depth}m timed out after {self.dive_timeout}s')
            return False
        
        self.get_logger().info(f'Dive to {target_depth}m completed')
        return True

    def wait_for_stability(self, stability_time):
        """Wait for vehicle to stabilize at depth and towing speed."""
        self.get_logger().info(f'Waiting {stability_time}s for stability at depth')
        
        start_time = self.get_clock().now()
        stable_start_time = None
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < self.stability_timeout:
            current_time = self.get_clock().now()
            
            # Check if depth and speed are stable
            if (self.current_depth is not None and 
                self.current_speed is not None and 
                abs(self.current_depth - self.dive_depth) < 0.05 and  # Depth stable within 5cm
                abs(self.current_speed - self.nominal_speed) < 0.1):  # Speed stable within 0.1 m/s
                
                if stable_start_time is None:
                    stable_start_time = current_time
                elif (current_time - stable_start_time).nanoseconds / 1e9 >= stability_time:
                    self.get_logger().info(f'Vehicle stable at depth {self.current_depth:.2f}m, speed {self.current_speed:.2f} m/s')
                    return True
            else:
                stable_start_time = None  # Reset if stability lost
            
            rclpy.spin_once(self, timeout_sec=0.1)
        
        self.get_logger().warn(f'Stability wait timed out after {self.stability_timeout}s')
        return False

    def disable_all_pids(self):
        """
        Disable ALL PID controllers for open-loop system identification.
        This is critical - we need raw input-output data without feedback.
        Uses Teensy as ground truth - checks current state before sending commands.
        """
        self.get_logger().info('')
        self.get_logger().info('🛑 DISABLING ALL PID CONTROLLERS (Open-Loop Mode)...')

        # Check if already disabled
        with self.data_lock:
            if (self.roll_enabled is False and
                self.depth_enabled is False and
                self.pitch_enabled is False and
                self.yaw_enabled is False):
                self.get_logger().info('✓ All controllers already disabled')
                return

        # Send burst of disable commands to ensure they're received
        self._publish_button_burst(
            (1 << 1) | (1 << 3) | (1 << 5) | (1 << 7),  # Disable roll, depth, pitch, yaw
            rate=2, duration=1.0,
            label='ALL PIDs DISABLE'
        )

        # Wait for Teensy confirmation
        self.get_logger().info('⏳ Waiting for Teensy confirmation...')
        start_time = time.time()
        while time.time() - start_time < 3.0:
            with self.data_lock:
                if (self.roll_enabled is False and
                    self.depth_enabled is False and
                    self.pitch_enabled is False and
                    self.yaw_enabled is False):
                    self.get_logger().info('✓ All controllers disabled (confirmed by Teensy)')
                    return
            time.sleep(0.1)

        self.get_logger().warn('⚠️  Controller disable commands sent but Teensy confirmation not received')

    def _publish_button_burst(self, value, rate=5, duration=2.0, label=None):
        """Publish button mask repeatedly to ensure delivery over UDP/ROS."""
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

    def publish_button_mask(self, mask):
        """Publish button mask value to enable/disable PID controllers."""
        msg = UInt16()
        msg.data = int(mask)
        self.button_mask_pub.publish(msg)
        self.get_logger().info(f'Published button mask: {mask:08b} (decimal: {mask})')

    def generate_chirp_signal(self, t):
        """
        Generate chirp (swept-frequency sinusoid) signal.
        Frequency sweeps from f_min to f_max over duration.
        """
        f0 = self.freq_min
        f1 = self.freq_max
        T = self.duration
        # Chirp: instantaneous frequency = f0 + (f1-f0)*t/T
        return self.amplitude * scipy_signal.chirp(t, f0, T, f1, method='linear')

    def generate_multisine_signal(self, t):
        """
        Generate multisine signal: sum of sinusoids at different frequencies.
        Good for exciting multiple modes simultaneously.
        """
        # Use 10 frequencies logarithmically spaced between f_min and f_max
        freqs = np.logspace(np.log10(self.freq_min), np.log10(self.freq_max), 10)
        signal = np.zeros_like(t)
        for f in freqs:
            # Random phase to avoid peak overlap
            phase = np.random.uniform(0, 2*np.pi)
            signal += np.sin(2 * np.pi * f * t + phase)
        # Normalize to desired amplitude
        return self.amplitude * signal / len(freqs)

    def generate_prbs_signal(self, t):
        """
        Generate Pseudo-Random Binary Sequence.
        BEST for identifying nonlinear systems like towed vehicles!
        
        PRBS provides:
        - Rich excitation across frequency spectrum
        - Better persistent excitation than chirp
        - More robust parameter estimates
        - Industry standard for nonlinear system ID
        """
        # Switch rate: how often the signal changes (Hz)
        switch_rate = (self.freq_min + self.freq_max) / 2
        num_switches = int(self.duration * switch_rate)
        
        # Generate PRBS using maximum-length sequence
        # This ensures good spectral properties
        # For better identification, use m-sequence if available
        try:
            # Try to use more sophisticated PRBS generation
            from scipy.signal import max_len_seq
            # Determine register length for desired number of switches
            register_len = int(np.ceil(np.log2(num_switches)))
            prbs_bits, _ = max_len_seq(register_len)
            
            # Repeat/truncate to match num_switches
            if len(prbs_bits) < num_switches:
                repeats = int(np.ceil(num_switches / len(prbs_bits)))
                prbs_bits = np.tile(prbs_bits, repeats)[:num_switches]
            else:
                prbs_bits = prbs_bits[:num_switches]
            
            # Convert 0/1 to -1/+1 and scale by amplitude
            pattern = np.where(prbs_bits == 0, -self.amplitude, self.amplitude)
            
        except ImportError:
            # Fallback to simple random switching
            pattern = np.random.choice([-self.amplitude, self.amplitude], size=num_switches)
        
        # Upsample to match time vector
        signal = np.zeros_like(t)
        samples_per_switch = len(t) // num_switches
        for i in range(num_switches):
            start_idx = i * samples_per_switch
            end_idx = min((i + 1) * samples_per_switch, len(t))
            signal[start_idx:end_idx] = pattern[i]
        
        return signal

    def generate_step_signal(self, t, actuator_idx):
        """
        Generate step input for a single actuator.
        Steps occur every duration/4 seconds.
        """
        step_duration = self.duration / 4
        signal = np.zeros_like(t)
        
        for i, time_val in enumerate(t):
            step_num = int(time_val / step_duration)
            if step_num % 2 == 0:
                signal[i] = self.amplitude
            else:
                signal[i] = -self.amplitude
        
        return signal

    def get_current_state_vector(self):
        """
        Get the current state vector for TOWED vehicle:
        x = [sway_vel, heave_vel, roll, pitch, yaw, surge_vel]ᵀ
        
        IMPORTANT: For a towed vehicle:
        - surge_vel (forward speed) is MEASURED but NOT CONTROLLED
        - It's an exogenous input provided by the towing boat
        - We include it for analysis and cross-coupling identification
        - The controllable states are: sway, heave, roll, pitch, yaw (5 states)
        
        Note: Velocities are in body frame from DVL
        Angles are in degrees (will convert to radians in MATLAB)
        """
        with self.data_lock:
            # Velocities (m/s)
            if self.dvl_velocity is not None:
                surge = self.dvl_velocity[0]  # forward (x) - TOWING SPEED (not controlled)
                sway = self.dvl_velocity[1]   # sideways (y) - controllable
                heave = self.dvl_velocity[2]  # vertical (z) - controllable
            else:
                surge = sway = heave = 0.0
            
            # Attitudes (degrees) - all controllable
            roll = self.current_roll if self.current_roll is not None else 0.0
            pitch = self.current_pitch if self.current_pitch is not None else 0.0
            yaw = self.current_yaw if self.current_yaw is not None else 0.0
        
        # Return with surge at the end to emphasize it's an exogenous input
        return np.array([sway, heave, roll, pitch, yaw, surge])

    def send_joy_commands(self, roll, pitch, yaw):
        """
        Send roll/pitch/yaw commands via sensor_msgs/Joy message.
        
        Your vehicle control flow:
        1. ROS /joy topic (sensor_msgs/Joy) 
        2. batman_interface subscribes, extracts axes
        3. Converts to UDP InPacket sent to Teensy firmware
        4. ActuatorManager processes via control effectiveness matrix
        5. 4 servo motors receive PWM commands (1000-2000 µs, neutral=1500)
        
        Axes mapping (per batman_interface_component.cpp line ~612):
        - axes[0] = yaw
        - axes[1] = pitch
        - axes[3] = roll
        
        Args:
            roll: Roll command (-1.0 to +1.0, normalized)
            pitch: Pitch command (-1.0 to +1.0, normalized)
            yaw: Yaw command (-1.0 to +1.0, normalized)
        """
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "lqr_sysid"
        
        # Populate axes according to batman_interface mapping
        # axes[0] = yaw, axes[1] = pitch, axes[2] = unused, axes[3] = roll
        msg.axes = [
            float(yaw),    # axes[0]
            float(pitch),  # axes[1]  
            0.0,           # axes[2] (unused)
            float(roll)    # axes[3]
        ]
        
        # No buttons pressed during sysid (button control via separate button_mask topic)
        msg.buttons = [0] * 8
        
        self.joy_pub.publish(msg)

    def wait_for_sensors(self, timeout=10.0):
        """Wait for all sensors to start publishing"""
        self.get_logger().info('⏳ Waiting for sensor data...')
        start_time = time.time()

        while (time.time() - start_time) < timeout:
            with self.data_lock:
                if (self.current_depth is not None and
                    self.current_pitch is not None and
                    self.current_roll is not None and
                    self.dvl_velocity is not None and
                    self.roll_enabled is not None):
                    self.get_logger().info('✓ All sensors active')
                    return True
            time.sleep(0.1)

        self.get_logger().error('✗ Timeout waiting for sensors!')
        return False

    def start_bag_recording(self):
        """Start ROS bag recording in a separate process"""
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        
        if self.bag_name:
            bag_name = f'{self.bag_name}_{timestamp}'
        else:
            bag_name = f'lqr_sysid_{self.experiment_type}_{timestamp}'
        
        self.bag_dir = os.path.join(self.output_dir, bag_name)
        
        self.get_logger().info(f'📼 Starting ROS bag recording: {bag_name}')
        
        # Start ros2 bag record in background
        # Record all topics (-a) to capture complete system state
        cmd = ['ros2', 'bag', 'record', '-a', '-o', self.bag_dir]
        
        try:
            self.bag_process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                preexec_fn=os.setsid  # Create new process group for clean shutdown
            )
            time.sleep(2.0)  # Give bag recorder time to start
            self.get_logger().info(f'✓ Bag recording started in: {self.bag_dir}')
            return True
        except Exception as e:
            self.get_logger().error(f'Failed to start bag recording: {e}')
            return False

    def stop_bag_recording(self):
        """Stop ROS bag recording gracefully"""
        if self.bag_process is None:
            return
        
        self.get_logger().info('⏹️  Stopping bag recording...')
        
        try:
            # Send SIGINT to the process group (Ctrl+C equivalent)
            os.killpg(os.getpgid(self.bag_process.pid), signal.SIGINT)
            
            # Wait for process to finish (with timeout)
            try:
                self.bag_process.wait(timeout=10.0)
                self.get_logger().info('✓ Bag recording stopped')
            except subprocess.TimeoutExpired:
                self.get_logger().warn('⚠️  Bag process did not stop cleanly, forcing...')
                self.bag_process.kill()
                self.bag_process.wait()
        except Exception as e:
            self.get_logger().error(f'Error stopping bag: {e}')
        
        self.bag_process = None

    def run_experiment(self):
        """Main experiment execution"""
        
        # Wait for sensors
        if not self.wait_for_sensors():
            return False

        # NEW: Dive to target depth for stable underwater dynamics
        if self.dive_depth > 0:
            self.get_logger().info('')
            self.get_logger().info('🌊 DIVING PHASE: Moving to underwater test depth')
            self.get_logger().info('='*60)
            
            if not self.dive_to_depth(self.dive_depth):
                self.get_logger().error('Failed to dive to target depth, aborting experiment')
                return False
            
            if not self.wait_for_stability(self.stability_timeout):
                self.get_logger().error('Failed to achieve stability at depth, aborting experiment')
                return False
            
            self.get_logger().info('✓ Vehicle stable at underwater depth')
            self.get_logger().info('')

        # Start bag recording BEFORE disabling PIDs
        if not self.start_bag_recording():
            self.get_logger().error('Failed to start bag recording, aborting experiment')
            return False

        # Disable all PIDs (CRITICAL for open-loop identification)
        self.disable_all_pids()
        time.sleep(1.0)

        self.get_logger().info('')
        self.get_logger().info('='*80)
        self.get_logger().info(f'STARTING {self.experiment_type.upper()} EXPERIMENT')
        self.get_logger().info('='*80)
        self.get_logger().info('')
        self.get_logger().info('⚠️  WARNING: All PIDs are DISABLED. Vehicle in open-loop mode.')
        self.get_logger().info('⚠️  Ensure the vehicle is in a safe test environment!')
        self.get_logger().info('')
        
        # Generate time vector
        dt = 1.0 / self.sampling_rate
        num_samples = int(self.duration * self.sampling_rate)
        time_vec = np.linspace(0, self.duration, num_samples)

        # Pre-generate excitation signals for each actuator
        excitation_signals = []
        for act_idx in range(4):
            if act_idx in self.actuator_channels:
                if self.experiment_type == 'chirp':
                    sig = self.generate_chirp_signal(time_vec)
                elif self.experiment_type == 'multisine':
                    sig = self.generate_multisine_signal(time_vec)
                elif self.experiment_type == 'prbs':
                    sig = self.generate_prbs_signal(time_vec)
                elif self.experiment_type == 'step':
                    sig = self.generate_step_signal(time_vec, act_idx)
                else:
                    sig = np.zeros_like(time_vec)
            else:
                # Actuator not being excited - set to nominal/zero
                sig = np.zeros_like(time_vec)
            
            excitation_signals.append(sig)
        
        excitation_signals = np.array(excitation_signals)  # Shape: (4, num_samples)

        self.get_logger().info('✓ Excitation signals generated')
        self.get_logger().info(f'  Duration: {self.duration}s')
        self.get_logger().info(f'  Samples: {num_samples}')
        self.get_logger().info(f'  dt: {dt:.4f}s ({self.sampling_rate}Hz)')
        self.get_logger().info('')
        self.get_logger().info('⚠️  TOWED VEHICLE MODE:')
        self.get_logger().info(f'  → Forward speed provided by surface boat towing')
        self.get_logger().info(f'  → Nominal towing speed: {self.nominal_speed:.2f} m/s')
        self.get_logger().info(f'  → Surface boat should maintain CONSTANT speed during experiment')
        self.get_logger().info(f'  → Surge velocity will be MEASURED (from DVL) but NOT controlled')
        self.get_logger().info('')
        
        # For your towed vehicle:
        # - NO surge thrust (pulled by surface boat)
        # - Control via roll/pitch/yaw commands → mapped to 4 control surfaces (servos)
        # - Servos create sway/heave forces and roll/pitch/yaw moments
        # - Forward motion creates cross-coupling (e.g., yaw → sideforce, pitch → lift)
        # 
        # Nominal commands: set to zero (neutral trim) since we're doing open-loop
        # perturbations around the trimmed condition at constant towing speed.
        nominal_commands = np.zeros(4)

        self.get_logger().info('🚀 Starting data collection...')
        self.get_logger().info('')
        
        self.experiment_active = True
        self.start_time = time.time()
        
        sample_idx = 0
        next_sample_time = self.start_time
        
        while sample_idx < num_samples:
            current_time = time.time()
            
            # Wait until next sample time
            if current_time < next_sample_time:
                time.sleep(0.0001)  # Small sleep to avoid busy-waiting
                continue
            
            # Get current actuator commands (nominal + excitation)
            # These are normalized -1 to +1 for roll/pitch/yaw axes
            actuator_commands = nominal_commands + excitation_signals[:, sample_idx]
            
            # Map the 4 excitation channels to roll/pitch/yaw commands
            # For LQR system ID, we can use:
            #   - actuator_commands[0] → roll  (axes[3] in Joy message)
            #   - actuator_commands[1] → pitch (axes[1] in Joy message) 
            #   - actuator_commands[2] → yaw   (axes[0] in Joy message)
            #   - actuator_commands[3] → (spare, could be used for thrust if needed)
            # 
            # Since Joy axes expect values in [-1, 1], we need to normalize our commands.
            # The excitation amplitude is already in a reasonable range, but let's clip to be safe.
            roll_cmd = np.clip(actuator_commands[0] / 100.0, -1.0, 1.0)   # Normalize from amplitude range
            pitch_cmd = np.clip(actuator_commands[1] / 100.0, -1.0, 1.0)
            yaw_cmd = np.clip(actuator_commands[2] / 100.0, -1.0, 1.0)
            
            # Send commands via /joy topic
            self.send_joy_commands(roll=roll_cmd, pitch=pitch_cmd, yaw=yaw_cmd)
            
            # Measure current state
            state_vector = self.get_current_state_vector()
            
            # Log data
            elapsed = current_time - self.start_time
            self.time_data.append(elapsed)
            self.state_data.append(state_vector)
            self.input_data.append(actuator_commands.copy())
            
            # Print progress every second
            if sample_idx % self.sampling_rate == 0:
                # State vector: [sway, heave, roll, pitch, yaw, surge]
                # Emphasize towing speed (surge) in output
                self.get_logger().info(
                    f'  [{elapsed:.1f}s / {self.duration:.1f}s] '
                    f'Tow speed: {state_vector[5]:.2f} m/s | '
                    f'State: [sway={state_vector[0]:.2f}, heave={state_vector[1]:.2f}, '
                    f'roll={state_vector[2]:.1f}°, pitch={state_vector[3]:.1f}°, yaw={state_vector[4]:.1f}°]'
                )
            
            # Update for next sample
            sample_idx += 1
            next_sample_time += dt

        self.experiment_active = False
        
        # Send zero commands to stop (neutral Joy message)
        self.send_joy_commands(roll=0.0, pitch=0.0, yaw=0.0)
        
        # Stop bag recording
        self.stop_bag_recording()
        
        self.get_logger().info('')
        self.get_logger().info('='*80)
        self.get_logger().info('EXPERIMENT COMPLETE')
        self.get_logger().info('='*80)
        self.get_logger().info(f'Collected {len(self.time_data)} samples')
        self.get_logger().info('')
        
        # Save data to the bag directory
        self.save_data()
        
        return True

    def save_data(self):
        """Save collected data in MATLAB-compatible .mat format to bag directory"""
        try:
            import scipy.io as sio
            
            # Convert lists to numpy arrays
            time_array = np.array(self.time_data)
            state_array = np.array(self.state_data)  # Shape: (N, 6)
            input_array = np.array(self.input_data)  # Shape: (N, 4)
            
            # Create filename with timestamp
            timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            filename = f'sysid_lqr_{self.experiment_type}_{timestamp}.mat'
            
            # Save to bag directory if available, otherwise use output_dir
            if self.bag_dir and os.path.exists(self.bag_dir):
                filepath = os.path.join(self.bag_dir, filename)
            else:
                filepath = os.path.join(self.output_dir, filename)
            
            # Save to .mat file
            # NOTE: State order reflects towed vehicle: controllable states first, then surge (exogenous)
            sio.savemat(filepath, {
                'time': time_array,
                'states': state_array,
                'inputs': input_array,
                'state_names': ['sway_vel', 'heave_vel', 'roll', 'pitch', 'yaw', 'surge_vel'],
                'input_names': ['roll_cmd', 'pitch_cmd', 'yaw_cmd', 'spare'],
                'sampling_rate': self.sampling_rate,
                'experiment_type': self.experiment_type,
                'freq_min': self.freq_min,
                'freq_max': self.freq_max,
                'amplitude': self.amplitude,
                'duration': self.duration,
                'nominal_speed': self.nominal_speed,
                'vehicle_type': 'towed',  # Important: identifies this as towed vehicle data
                'notes': 'Surge velocity (forward speed) is exogenous input from towing boat, not controlled'
            })
            
            self.get_logger().info(f'✓ Data saved to: {filepath}')
            
            # Calculate and report data quality metrics
            surge_vel = state_array[:, 5]
            mean_speed = np.mean(surge_vel)
            std_speed = np.std(surge_vel)
            cv_speed = std_speed / mean_speed if mean_speed > 0 else 0
            
            self.get_logger().info('')
            self.get_logger().info('📊 Data Quality Metrics:')
            self.get_logger().info(f'  Towing speed: {mean_speed:.3f} ± {std_speed:.3f} m/s')
            self.get_logger().info(f'  Coefficient of variation: {cv_speed:.1%}')
            
            if cv_speed < 0.05:
                self.get_logger().info('  ✓ Excellent speed consistency (<5%)')
            elif cv_speed < 0.10:
                self.get_logger().info('  ✓ Good speed consistency (<10%)')
            elif cv_speed < 0.15:
                self.get_logger().info('  ⚠️  Marginal speed consistency (10-15%)')
            else:
                self.get_logger().info('  ❌ Poor speed consistency (>15%) - consider repeating')
            
            self.get_logger().info('')
            self.get_logger().info('📁 All experiment files saved to:')
            if self.bag_dir:
                self.get_logger().info(f'   {self.bag_dir}')
                self.get_logger().info('   ├── (ROS bag files)')
                self.get_logger().info(f'   └── {filename}')
            else:
                self.get_logger().info(f'   {filepath}')
            self.get_logger().info('')
            self.get_logger().info('MATLAB Analysis Instructions for TOWED Vehicle:')
            self.get_logger().info('  IMPORTANT: This is TOWED vehicle data - surge is exogenous input!')
            self.get_logger().info('')
            self.get_logger().info('  1. Load the .mat file in MATLAB:')
            self.get_logger().info(f"     >> data = load('{filename}');")
            self.get_logger().info('  2. Separate controllable states from surge (exogenous):')
            self.get_logger().info('     >> controllable_states = data.states(:, 1:5);  % [sway, heave, roll, pitch, yaw]')
            self.get_logger().info('     >> surge_vel = data.states(:, 6);              % Towing speed (measured)')
            self.get_logger().info('  3. Create iddata object (5 controllable states):')
            self.get_logger().info('     >> exp_data = iddata(controllable_states, data.inputs(:,1:3), 1/data.sampling_rate);')
            self.get_logger().info('  4. Check towing speed consistency:')
            self.get_logger().info('     >> mean_tow_speed = mean(surge_vel)')
            self.get_logger().info('     >> std_tow_speed = std(surge_vel)')
            self.get_logger().info('     >> % Ideally std should be < 10% of mean')
            self.get_logger().info('  5. Estimate state-space model:')
            self.get_logger().info('     >> sys = ssest(exp_data, 5);  % 5 controllable states')
            self.get_logger().info('  6. Extract A and B matrices:')
            self.get_logger().info('     >> [A, B, C, D] = ssdata(sys);')
            self.get_logger().info('  7. Optional - analyze surge coupling effects:')
            self.get_logger().info('     >> % Include surge as measured disturbance for advanced analysis')
            self.get_logger().info('')
            
        except ImportError:
            self.get_logger().error('scipy.io not available! Install scipy to save .mat files')
            # Fallback: save as CSV
            self.save_data_csv()
    
    def save_data_csv(self):
        """Fallback: save data as CSV files"""
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        
        # Use bag directory if available
        output_path = self.bag_dir if (self.bag_dir and os.path.exists(self.bag_dir)) else self.output_dir
        
        # Save time
        time_file = os.path.join(output_path, f'time_{timestamp}.csv')
        np.savetxt(time_file, self.time_data, delimiter=',')
        
        # Save states (towed vehicle: controllable states + surge)
        state_file = os.path.join(output_path, f'states_{timestamp}.csv')
        np.savetxt(state_file, self.state_data, delimiter=',', 
                   header='sway_vel,heave_vel,roll,pitch,yaw,surge_vel_exogenous')
        
        # Save inputs
        input_file = os.path.join(output_path, f'inputs_{timestamp}.csv')
        np.savetxt(input_file, self.input_data, delimiter=',',
                   header='roll_cmd,pitch_cmd,yaw_cmd,spare')
        
        self.get_logger().info(f'✓ Data saved as CSV to: {output_path}')


def main():
    parser = argparse.ArgumentParser(
        description='LQR System Identification Data Collection',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Chirp signal on all actuators (recommended for initial testing)
  python3 sysid_lqr_data_collection.py --experiment chirp --duration 120 \\
      --freq-range 0.1 5.0 --amplitude 50 --dive-depth 2.0

  # Multisine excitation (faster data collection)
  python3 sysid_lqr_data_collection.py --experiment multisine --duration 60 \\
      --freq-range 0.1 5.0 --amplitude 50 --dive-depth 3.0

  # Excite only actuators 0 and 1 (e.g., for surge dynamics)
  python3 sysid_lqr_data_collection.py --experiment chirp --actuators 0 1 \\
      --duration 90 --amplitude 30 --dive-depth 1.5

  # Step response test
  python3 sysid_lqr_data_collection.py --experiment step --duration 60 --amplitude 50

  # With nominal towing speed (REQUIRED - set to surface boat's speed)
  python3 sysid_lqr_data_collection.py --experiment chirp --nominal-speed 1.5 \\
      --duration 120 --freq-range 0.1 5.0 --dive-depth 2.5

  # Surface testing (no diving phase)
  python3 sysid_lqr_data_collection.py --experiment chirp --dive-depth 0 \\
      --duration 60 --amplitude 30

TOWED VEHICLE NOTES:
  - Your vehicle is TOWED by a surface boat (no surge thrust)
  - --nominal-speed should match the SURFACE BOAT'S CONSTANT SPEED
  - The surface boat operator must maintain STEADY speed during experiment
  - Forward velocity is MEASURED (from DVL) but NOT controlled by the vehicle
  - Control surfaces provide sway/heave forces and roll/pitch/yaw moments only
  - --dive-depth > 0 enables underwater testing for more realistic dynamics
  - Surface testing (--dive-depth 0) may not capture true underwater behavior

SAFETY NOTES:
  - This script DISABLES all PID controllers (open-loop mode)
  - Ensure adequate clearance from obstacles and bottom
  - Have manual override ready
  - Coordinate with surface boat operator (constant speed is critical)
  - Start with small amplitudes and short durations
  - Monitor vehicle behavior, depth, AND towing speed closely
  - Underwater testing requires good depth control and stability

MATLAB Post-Processing for TOWED Vehicle:
  After running this script, use the generated .mat file in MATLAB:
  
  >> data = load('sysid_lqr_chirp_YYYYMMDD_HHMMSS.mat');
  >> controllable_states = data.states(:, 1:5);  % Exclude surge (exogenous)
  >> surge_vel = data.states(:, 6);  % Towing speed
  >> exp_data = iddata(controllable_states, data.inputs(:,1:3), 1/data.sampling_rate);
  >> sys = ssest(exp_data, 5);  % 5 controllable states
  >> [A, B, C, D] = ssdata(sys);
  >> save('tuv_model.mat', 'A', 'B', 'C', 'D', 'mean_tow_speed', mean(surge_vel));
  
  NOTE: If --dive-depth > 0 was used, this model represents UNDERWATER dynamics.
        Surface testing (--dive-depth 0) may produce different results.
        """)

    parser.add_argument('--experiment', type=str, required=True,
                       choices=['chirp', 'multisine', 'step', 'prbs'],
                       help='Type of excitation signal to use')
    parser.add_argument('--duration', type=float, default=120.0,
                       help='Experiment duration in seconds (default: 120)')
    parser.add_argument('--freq-range', nargs=2, type=float, default=[0.1, 5.0],
                       metavar=('F_MIN', 'F_MAX'),
                       help='Frequency range for excitation in Hz (default: 0.1 5.0)')
    parser.add_argument('--amplitude', type=float, default=50.0,
                       help='Excitation amplitude in actuator units (default: 50)')
    parser.add_argument('--actuators', nargs='+', type=int, default=[0, 1, 2, 3],
                       choices=[0, 1, 2, 3],
                       help='Which actuators to excite (default: all)')
    parser.add_argument('--sample-rate', type=float, default=200.0,
                       help='Data sampling rate in Hz (default: 200)')
    parser.add_argument('--nominal-speed', type=float, default=1.5,
                       help='Nominal TOWING speed (surface boat speed) for linearization point in m/s (default: 1.5). This is the constant speed the surface boat should maintain during the experiment.')
    parser.add_argument('--dive-depth', type=float, default=2.0,
                       help='Target depth for underwater testing in meters (default: 2.0). Set to 0 to skip diving phase.')
    parser.add_argument('--dive-timeout', type=float, default=60.0,
                       help='Maximum time to wait for dive completion in seconds (default: 60)')
    parser.add_argument('--stability-timeout', type=float, default=30.0,
                       help='Time to wait for stability at depth before starting experiment in seconds (default: 30)')
    parser.add_argument('--output-dir', type=str, default='./sysid_data',
                       help='Output directory for data files (default: ./sysid_data)')
    parser.add_argument('--bag-name', type=str, default=None,
                       help='Custom name for ROS bag recording (timestamp will be appended)')

    args = parser.parse_args()

    # Safety checks
    if args.duration > 300:
        print(f"WARNING: Long experiment duration ({args.duration}s)!")
        response = input("Continue? (y/N): ")
        if response.lower() != 'y':
            sys.exit(0)

    if args.amplitude > 200:
        print(f"WARNING: Large excitation amplitude ({args.amplitude})!")
        response = input("This may cause aggressive motion. Continue? (y/N): ")
        if response.lower() != 'y':
            sys.exit(0)

    # Initialize ROS
    rclpy.init()

    node = LQRSysIDExperiment(args)
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    # Start spinning in separate thread
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Handle Ctrl+C gracefully
    def signal_handler(sig, frame):
        node.get_logger().warn('\n⚠️  Experiment interrupted by user!')
        if node.experiment_active:
            node.get_logger().info('Emergency: sending zero commands...')
            node.send_joy_commands(roll=0.0, pitch=0.0, yaw=0.0)
        # Stop bag recording if active
        if node.bag_process is not None:
            node.stop_bag_recording()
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
            node.send_joy_commands(roll=0.0, pitch=0.0, yaw=0.0)

        # Stop bag recording if active
        if node.bag_process is not None:
            node.stop_bag_recording()

        executor.shutdown()
        rclpy.shutdown()
        sys.exit(1)


if __name__ == '__main__':
    main()
