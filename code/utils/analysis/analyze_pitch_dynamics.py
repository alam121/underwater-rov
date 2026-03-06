#!/usr/bin/env python3
"""
Pitch Dynamics Analysis Tool for Towed Underwater Vehicle

This script analyzes pitch control dynamics from ROS2 bag recordings to:
1. Plot pitch angle vs joystick input over time
2. Identify step responses during maximum joystick deflection
3. Calculate time constant (τ) assuming first-order lag dynamics
4. Generate diagnostic plots for system identification

The system is modeled as a first-order lag:
    θ(s) / u(s) = K / (τs + 1)

Where:
    - θ is the pitch angle (degrees, positive = pitching up/nose up)
    - u is the joystick pitch command (normalized -1 to +1)
    - K is the steady-state gain (deg/command)
    - τ is the time constant (seconds)

IMU Orientation: Set IMU_FLIPPED = True if IMU is installed upside down
(negative raw pitch readings = pitching up). The script automatically corrects
pitch and pitch rate signs for proper analysis.
"""

import rosbag2_py
import argparse
import pandas as pd
import numpy as np
import math
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from scipy.optimize import curve_fit
from scipy.signal import butter, filtfilt, find_peaks
from rclpy.serialization import deserialize_message
import os
from datetime import datetime

# ROS Message Imports
from sensor_msgs.msg import Imu, Joy
from std_msgs.msg import UInt8, Float32

# atl_msgs is optional for backward compatibility with old bags.
# If atl_msgs isn't importable in the current environment, we'll fall
# back to deserializing generically and access .depth / servo fields
# dynamically when needed.
try:
    from atl_msgs.msg import ServosInput, Depth
    HAS_ATL_MSGS = True
except Exception:
    ServosInput = None
    Depth = None
    HAS_ATL_MSGS = False

# --- Configuration ---
IMU_TOPIC = '/imu'
JOY_TOPIC = '/joy'
DEPTH_TOPIC = '/depth'
ROLL_PID_ACTIVE_TOPIC = '/roll_pid_active'
DEPTH_PID_ACTIVE_TOPIC = '/depth_pid_active'

# Analysis parameters
PITCH_JOYSTICK_INDEX = 1  # axes[1] from atl_passthrough_component.cpp
FILTER_CUTOFF_HZ = 3.0    # Low-pass filter cutoff frequency
MIN_STEP_DURATION = 2.0   # Minimum duration (s) for a valid step input
MAX_JOYSTICK_THRESHOLD = 0.8  # Threshold to detect "maximum throttle" (80% of full scale)
MIN_DEPTH_CHANGE = 0.5    # Minimum depth change (m) to consider step valid (filters out LEVEL cases)

# Analysis mode for depth PID interference
# When True, INCLUDES cases where depth PID was active but pitch dominated (vehicle still surfaced)
# When False, only analyzes cases without depth PID active (pure pitch response)
INCLUDE_DEPTH_PID_CASES = True  # Analyze pitch authority even when depth PID fights it

# IMU orientation correction
# Set to True if your IMU is flipped (negative pitch = pitching up, should cause depth to decrease)
IMU_FLIPPED = True        # YOUR IMU: negative pitch means pitch-up → depth should decrease


def quaternion_to_euler(x, y, z, w):
    """Convert quaternion (x, y, z, w) to Euler angles (roll, pitch, yaw) in radians."""
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = max(-1.0, min(1.0, t2))  # Clamp to [-1, 1]
    pitch = math.asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)

    return roll, pitch, yaw


def apply_lowpass_filter(data, cutoff_hz, fs):
    """Apply a low-pass Butterworth filter to remove high-frequency noise."""
    nyquist = 0.5 * fs
    normal_cutoff = cutoff_hz / nyquist
    b, a = butter(3, normal_cutoff, btype='low')
    return filtfilt(b, a, data)


def first_order_response(t, K, tau, t0, y0):
    """
    First-order step response model:
    y(t) = y0 + K * (1 - exp(-(t - t0) / tau))

    Parameters:
        t: time array
        K: steady-state gain (final value - initial value)
        tau: time constant
        t0: start time of step
        y0: initial value
    """
    return y0 + K * (1.0 - np.exp(-(t - t0) / tau))


def extract_bag_data(bag_path):
    """
    Extract IMU (pitch angle) and joystick (pitch command) data from ROS2 bag.

    Returns:
        pandas.DataFrame with columns: Time, Pitch_deg, Joy_Pitch, Roll_PID_Active
    """
    print(f"Opening rosbag: {bag_path}")
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions('', '')

    try:
        reader.open(storage_options, converter_options)
    except Exception as e:
        print(f"Error opening rosbag: {e}")
        return None

    # Check available topics
    topic_types = reader.get_all_topics_and_types()
    type_map = {topic.name: topic.type for topic in topic_types}

    print("\nAvailable topics in bag:")
    for name, mtype in type_map.items():
        print(f"  {name}: {mtype}")

    # Message type mapping - choose depth message type dynamically based on bag contents
    TOPIC_MSG_MAP = {
        IMU_TOPIC: Imu,
        JOY_TOPIC: Joy,
        ROLL_PID_ACTIVE_TOPIC: UInt8,
        DEPTH_PID_ACTIVE_TOPIC: UInt8,
    }

    # If the depth topic exists in the bag, prefer std_msgs/Float32 if that's what's recorded;
    # otherwise fall back to atl_msgs/Depth (if present in the environment/bag).
    if DEPTH_TOPIC in type_map:
        depth_type = type_map[DEPTH_TOPIC]
        if 'std_msgs/msg/Float32' in depth_type or 'std_msgs/Float32' in depth_type:
            TOPIC_MSG_MAP[DEPTH_TOPIC] = Float32
        else:
            # If atl_msgs is importable, use the Depth class; otherwise
            # leave None and we'll deserialize generically below.
            TOPIC_MSG_MAP[DEPTH_TOPIC] = Depth if HAS_ATL_MSGS else None

    # Data storage
    imu_data = []
    joy_data = []
    depth_data = []
    roll_pid_data = []
    depth_pid_data = []

    # Set up topic filter
    topics_to_read = [IMU_TOPIC, JOY_TOPIC]

    # Add depth topic if available
    if DEPTH_TOPIC in type_map:
        topics_to_read.append(DEPTH_TOPIC)

    # Add optional topics if they exist
    if ROLL_PID_ACTIVE_TOPIC in type_map:
        topics_to_read.append(ROLL_PID_ACTIVE_TOPIC)
    if DEPTH_PID_ACTIVE_TOPIC in type_map:
        topics_to_read.append(DEPTH_PID_ACTIVE_TOPIC)

    reader.set_filter(rosbag2_py.StorageFilter(topics=topics_to_read))

    print(f"\nReading topics: {', '.join(topics_to_read)}")
    if IMU_FLIPPED:
        print("Note: IMU orientation correction enabled (flipped IMU: negative raw pitch = pitching up)")

    start_time = None
    message_count = 0

    while reader.has_next():
        topic, data, t_stamp = reader.read_next()
        message_count += 1

        if start_time is None:
            start_time = t_stamp

        time_sec = (t_stamp - start_time) / 1e9

        # Determine the expected msg class for this topic. If the value is None
        # it means we should attempt a generic deserialization (no specific class).
        if topic not in TOPIC_MSG_MAP:
            continue
        msg_type = TOPIC_MSG_MAP.get(topic)

        try:
            if msg_type is None:
                # Generic deserialization when specific msg class isn't importable
                msg = deserialize_message(data, object)
            else:
                msg = deserialize_message(data, msg_type)
        except Exception as e:
            print(f"Warning: Failed to deserialize message from {topic}: {e}")
            continue

        # Process IMU data
        if topic == IMU_TOPIC:
            roll, pitch, yaw = quaternion_to_euler(
                msg.orientation.x, msg.orientation.y,
                msg.orientation.z, msg.orientation.w
            )

            # Apply IMU orientation correction if IMU is flipped
            if IMU_FLIPPED:
                pitch = -pitch  # Negate pitch for flipped IMU (negative pitch = pitching up)

            imu_data.append({
                'Time': time_sec,
                'Pitch_rad': pitch,
                'Pitch_deg': np.degrees(pitch),
                'Pitch_Rate_rad_s': msg.angular_velocity.y if not IMU_FLIPPED else -msg.angular_velocity.y,  # rad/s (body frame Y)
                'Pitch_Rate_deg_s': np.degrees(msg.angular_velocity.y) if not IMU_FLIPPED else -np.degrees(msg.angular_velocity.y),  # deg/s
                'Roll_Rate_rad_s': msg.angular_velocity.x,  # rad/s (body frame X)
                'Yaw_Rate_rad_s': msg.angular_velocity.z,   # rad/s (body frame Z)
            })

        # Process Joystick data
        elif topic == JOY_TOPIC:
            if len(msg.axes) > PITCH_JOYSTICK_INDEX:
                joy_data.append({
                    'Time': time_sec,
                    'Joy_Pitch': msg.axes[PITCH_JOYSTICK_INDEX],
                })

        # Process Depth data
        elif topic == DEPTH_TOPIC:
            # msg may be std_msgs/Float32, atl_msgs/Depth, or a generic deserialized object
            depth_val = None
            if hasattr(msg, 'data'):
                depth_val = float(msg.data)
            elif hasattr(msg, 'depth'):
                depth_val = float(msg.depth)
            else:
                # try to coerce
                try:
                    depth_val = float(msg)
                except Exception:
                    depth_val = None

            if depth_val is not None:
                depth_data.append({
                    'Time': time_sec,
                    'Depth_m': depth_val,
                })

        # Process Roll PID active flag
        elif topic == ROLL_PID_ACTIVE_TOPIC:
            roll_pid_data.append({
                'Time': time_sec,
                'Roll_PID_Active': msg.data
            })

        # Process Depth PID active flag
        elif topic == DEPTH_PID_ACTIVE_TOPIC:
            depth_pid_data.append({
                'Time': time_sec,
                'Depth_PID_Active': msg.data
            })

    print(f"\nRead {message_count} messages from bag")
    print(f"  IMU messages: {len(imu_data)}")
    print(f"  Joy messages: {len(joy_data)}")
    print(f"  Depth messages: {len(depth_data)}")
    print(f"  Roll PID messages: {len(roll_pid_data)}")
    print(f"  Depth PID messages: {len(depth_pid_data)}")

    if not imu_data or not joy_data:
        print("Error: Missing required data (IMU or Joy)")
        return None

    # Create DataFrames
    imu_df = pd.DataFrame(imu_data).sort_values(by='Time')
    joy_df = pd.DataFrame(joy_data).sort_values(by='Time')

    # Merge data using time-based alignment
    df = pd.merge_asof(imu_df, joy_df, on='Time', direction='nearest', tolerance=0.1)

    # Add depth data if available
    if depth_data:
        depth_df = pd.DataFrame(depth_data).sort_values(by='Time')
        df = pd.merge_asof(df, depth_df, on='Time', direction='nearest', tolerance=0.1)
        print(f"  Depth range: {df['Depth_m'].min():.2f}m to {df['Depth_m'].max():.2f}m")
    else:
        df['Depth_m'] = np.nan
        print("  Warning: No depth data available")

    # Add PID active flags if available
    if roll_pid_data:
        roll_pid_df = pd.DataFrame(roll_pid_data).sort_values(by='Time')
        df = pd.merge_asof(df, roll_pid_df, on='Time', direction='nearest', tolerance=0.5)
    else:
        df['Roll_PID_Active'] = 0

    if depth_pid_data:
        depth_pid_df = pd.DataFrame(depth_pid_data).sort_values(by='Time')
        df = pd.merge_asof(df, depth_pid_df, on='Time', direction='nearest', tolerance=0.5)
    else:
        df['Depth_PID_Active'] = 0

    # Clean up NaN values but keep rows that lack depth (we can still analyze pitch).
    # Require IMU pitch and joystick pitch to be present.
    df = df.dropna(subset=['Pitch_deg', 'Joy_Pitch'])

    if df.empty:
        print("Error: No valid aligned data")
        return None

    print(f"\nAligned dataset: {len(df)} samples")
    print(f"Time range: {df['Time'].min():.2f}s to {df['Time'].max():.2f}s")
    print(f"Duration: {df['Time'].max() - df['Time'].min():.2f}s")

    return df


def detect_step_inputs(df, min_duration=MIN_STEP_DURATION, threshold=MAX_JOYSTICK_THRESHOLD):
    """
    Detect periods where joystick is held at maximum (or near-maximum) deflection.

    Returns:
        list of tuples: [(start_idx, end_idx, direction), ...]
        where direction is 'up' (positive) or 'down' (negative)
    """
    joy = df['Joy_Pitch'].values
    time = df['Time'].values

    # Detect periods above threshold
    above_threshold = np.abs(joy) >= threshold

    # Find transitions
    transitions = np.diff(above_threshold.astype(int))
    starts = np.where(transitions == 1)[0] + 1
    ends = np.where(transitions == -1)[0] + 1

    # Handle edge cases
    if above_threshold[0]:
        starts = np.concatenate([[0], starts])
    if above_threshold[-1]:
        ends = np.concatenate([ends, [len(joy) - 1]])

    # Filter by duration and classify direction
    step_inputs = []
    for start_idx, end_idx in zip(starts, ends):
        duration = time[end_idx] - time[start_idx]
        if duration >= min_duration:
            avg_joy = np.mean(joy[start_idx:end_idx])
            direction = 'up' if avg_joy > 0 else 'down'
            step_inputs.append((start_idx, end_idx, direction, duration))

    print(f"\nDetected {len(step_inputs)} step inputs (duration >= {min_duration}s):")
    for i, (start_idx, end_idx, direction, duration) in enumerate(step_inputs):
        print(f"  Step {i+1}: t={time[start_idx]:.2f}s to {time[end_idx]:.2f}s, "
              f"duration={duration:.2f}s, direction={direction}")

    return step_inputs


def calculate_time_constant(time, pitch, joy, start_idx, end_idx):
    """
    Calculate time constant by fitting first-order response to a step input.

    Returns:
        dict with keys: tau (time constant), K (gain), R2 (goodness of fit), fit_params
    """
    # Extract the segment
    t = time[start_idx:end_idx]
    y = pitch[start_idx:end_idx]
    u = joy[start_idx:end_idx]

    if len(t) < 10:
        return None

    # Normalize time to start at 0
    t_norm = t - t[0]
    t0 = 0
    y0 = y[0]

    # Initial guess for parameters
    y_final = y[-1]
    K_init = y_final - y0
    tau_init = 1.0  # Initial guess: 1 second

    # Detect if response is reaching steady-state
    # (Check if the last 20% of data has low variance)
    tail_length = max(1, len(y) // 5)
    tail_variance = np.var(y[-tail_length:])

    try:
        # Fit first-order model
        popt, pcov = curve_fit(
            lambda t, K, tau: first_order_response(t, K, tau, t0, y0),
            t_norm, y,
            p0=[K_init, tau_init],
            bounds=([-50, 0.01], [50, 20.0]),  # Reasonable bounds for pitch
            maxfev=5000
        )

        K_fit, tau_fit = popt

        # Calculate R²
        y_pred = first_order_response(t_norm, K_fit, tau_fit, t0, y0)
        ss_res = np.sum((y - y_pred) ** 2)
        ss_tot = np.sum((y - np.mean(y)) ** 2)
        r2 = 1 - (ss_res / ss_tot) if ss_tot > 0 else 0

        # Calculate settling time (time to reach 95% of final value)
        t_settling = 3 * tau_fit  # For first-order system, ~95% at 3τ

        return {
            'tau': tau_fit,
            'K': K_fit,
            'R2': r2,
            'y0': y0,
            't0': t[0],
            'y_final': y0 + K_fit,
            't_settling': t_settling,
            'tail_variance': tail_variance,
            'fit_params': popt,
            't_norm': t_norm,
            'y_actual': y,
            'y_pred': y_pred
        }

    except Exception as e:
        print(f"  Warning: Curve fitting failed: {e}")
        return None


def plot_overview(df, output_dir):
    """Plot overview of pitch angle, pitch rate, depth, and joystick input over entire experiment."""
    # Check if depth data is available
    has_depth = 'Depth_m' in df.columns and not df['Depth_m'].isna().all()

    # Adjust layout based on available data
    if has_depth:
        fig = plt.figure(figsize=(16, 14), constrained_layout=True)
        gs = GridSpec(6, 1, figure=fig, height_ratios=[2, 2, 2, 2, 1, 1], hspace=0.3)
    else:
        fig = plt.figure(figsize=(16, 12), constrained_layout=True)
        gs = GridSpec(5, 1, figure=fig, height_ratios=[2, 2, 2, 1, 1], hspace=0.3)

    time = df['Time'].values
    pitch_deg = df['Pitch_deg'].values
    pitch_rate_deg_s = df['Pitch_Rate_deg_s'].values
    joy_pitch = df['Joy_Pitch'].values
    roll_pid_active = df['Roll_PID_Active'].values
    depth_pid_active = df['Depth_PID_Active'].values

    if has_depth:
        depth_m = df['Depth_m'].values
    ax1 = fig.add_subplot(gs[0])
    ax1.plot(time, pitch_deg, 'b-', linewidth=1.5, label='Pitch Angle')
    ax1.set_ylabel('Pitch Angle (deg)', fontsize=12, fontweight='bold')
    ax1.set_title('Pitch Dynamics Overview with Angular Velocity and Depth', fontsize=14, fontweight='bold')
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc='upper right')

    # Plot 2: Pitch Rate (Angular Velocity)
    ax2 = fig.add_subplot(gs[1], sharex=ax1)
    ax2.plot(time, pitch_rate_deg_s, 'g-', linewidth=1.5, label='Pitch Rate (from IMU)')
    ax2.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
    ax2.set_ylabel('Pitch Rate (deg/s)', fontsize=12, fontweight='bold')
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc='upper right')

    # Plot 3: Depth (if available)
    if has_depth:
        ax3 = fig.add_subplot(gs[2], sharex=ax1)
        ax3.plot(time, depth_m, 'm-', linewidth=1.5, label='Depth')
        ax3.set_ylabel('Depth (m)', fontsize=12, fontweight='bold')
        ax3.invert_yaxis()  # Invert so increasing depth goes down
        ax3.grid(True, alpha=0.3)
        ax3.legend(loc='upper right')

        # Add annotation showing if vehicle is climbing (depth decreasing)
        depth_change = depth_m[-1] - depth_m[0]
        if depth_change < -MIN_DEPTH_CHANGE:
            ax3.text(0.02, 0.95, f'CLIMBING ↑ ({-depth_change:.2f}m)', transform=ax3.transAxes,
                    fontsize=12, fontweight='bold', color='green',
                    bbox=dict(boxstyle='round', facecolor='lightgreen', alpha=0.7),
                    verticalalignment='top')
        elif depth_change > MIN_DEPTH_CHANGE:
            ax3.text(0.02, 0.95, f'DESCENDING ↓ ({depth_change:.2f}m)', transform=ax3.transAxes,
                    fontsize=12, fontweight='bold', color='red',
                    bbox=dict(boxstyle='round', facecolor='lightcoral', alpha=0.7),
                    verticalalignment='top')

        next_plot_idx = 3
    else:
        next_plot_idx = 2

    # Plot N: Joystick input
    ax_joy = fig.add_subplot(gs[next_plot_idx], sharex=ax1)
    ax_joy.plot(time, joy_pitch, 'r-', linewidth=1.5, label='Pitch Command')
    ax_joy.axhline(y=MAX_JOYSTICK_THRESHOLD, color='k', linestyle='--', alpha=0.5, label='Max Threshold')
    ax_joy.axhline(y=-MAX_JOYSTICK_THRESHOLD, color='k', linestyle='--', alpha=0.5)
    ax_joy.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
    ax_joy.set_ylabel('Joystick Pitch\n(normalized)', fontsize=12, fontweight='bold')
    ax_joy.set_ylim([-1.1, 1.1])
    ax_joy.grid(True, alpha=0.3)
    ax_joy.legend(loc='upper right')

    # Plot N+1: Roll PID Active
    ax_roll = fig.add_subplot(gs[next_plot_idx + 1], sharex=ax1)
    ax_roll.fill_between(time, 0, roll_pid_active,
                     color='orange', alpha=0.5, label='Roll PID Active')
    ax_roll.set_ylabel('Roll PID', fontsize=10, fontweight='bold')
    ax_roll.set_ylim([-0.1, 1.1])
    ax_roll.set_yticks([0, 1])
    ax_roll.grid(True, alpha=0.3)
    ax_roll.legend(loc='upper right', fontsize=9)

    # Plot N+2: Depth PID Active
    ax_depth = fig.add_subplot(gs[next_plot_idx + 2], sharex=ax1)
    ax_depth.fill_between(time, 0, depth_pid_active,
                     color='cyan', alpha=0.5, label='Depth PID Active')
    ax_depth.set_ylabel('Depth PID', fontsize=10, fontweight='bold')
    ax_depth.set_xlabel('Time (s)', fontsize=12, fontweight='bold')
    ax_depth.set_ylim([-0.1, 1.1])
    ax_depth.set_yticks([0, 1])
    ax_depth.grid(True, alpha=0.3)
    ax_depth.legend(loc='upper right', fontsize=9)

    # plt.tight_layout()  # Not needed with constrained_layout=True
    output_path = os.path.join(output_dir, 'pitch_overview.png')
    plt.savefig(output_path, dpi=300, bbox_inches='tight')
    print(f"Saved: {output_path}")
    plt.close()


def plot_step_response(df, step_inputs, output_dir):
    """Plot individual step responses with fitted curves, including pitch rate and depth."""
    time = df['Time'].values
    pitch = df['Pitch_deg'].values
    pitch_rate = df['Pitch_Rate_deg_s'].values
    joy = df['Joy_Pitch'].values
    depth_pid_active = df['Depth_PID_Active'].values if 'Depth_PID_Active' in df.columns else np.zeros_like(time)

    # Check if depth data is available
    has_depth = 'Depth_m' in df.columns and not df['Depth_m'].isna().all()
    if has_depth:
        depth = df['Depth_m'].values

    results = []
    results_with_depth_pid = []  # Track which had depth PID active

    for i, (start_idx, end_idx, direction, duration) in enumerate(step_inputs):
        # Check if depth PID was active during this step
        depth_pid_seg = depth_pid_active[start_idx:end_idx]
        depth_pid_was_active = np.mean(depth_pid_seg) > 0.5  # Active if >50% of time

        # Check depth change if available (filter out LEVEL maneuvers)
        if has_depth:
            depth_seg_check = depth[start_idx:end_idx]
            depth_change_check = depth_seg_check[-1] - depth_seg_check[0]

            # Skip if depth change is too small (LEVEL maneuver, not dynamic enough)
            if abs(depth_change_check) < MIN_DEPTH_CHANGE:
                pid_note = " (depth PID active)" if depth_pid_was_active else ""
                print(f"  Step {i+1}: Depth change too small ({abs(depth_change_check):.2f}m < {MIN_DEPTH_CHANGE}m), skipping (LEVEL maneuver){pid_note}")
                continue

            # Check sign consistency: pitch-up should decrease depth (for flipped IMU)
            if IMU_FLIPPED:
                # For flipped IMU: positive joy = pitch-up = negative pitch = depth decrease
                # So we expect: positive joy → depth_change < 0
                avg_joy_check = np.mean(joy[start_idx:end_idx])
                if (avg_joy_check > 0 and depth_change_check > 0) or (avg_joy_check < 0 and depth_change_check < 0):
                    pid_note = " (depth PID active)" if depth_pid_was_active else ""
                    print(f"  Step {i+1}: Sign inconsistency - joy={avg_joy_check:.2f}, depth_change={depth_change_check:.2f}m, skipping{pid_note}")
                    continue

        # Calculate time constant for this step
        result = calculate_time_constant(time, pitch, joy, start_idx, end_idx)

        if result is None:
            pid_note = " (depth PID active)" if depth_pid_was_active else ""
            print(f"  Step {i+1}: Fitting failed, skipping{pid_note}")
            continue

        # Store the result with metadata about depth PID
        result['depth_pid_active'] = depth_pid_was_active
        result['step_index'] = i + 1
        results.append(result)
        if depth_pid_was_active:
            results_with_depth_pid.append(result)

        # Create plot with variable number of subplots
        if has_depth:
            fig, (ax1, ax2, ax3, ax4) = plt.subplots(4, 1, figsize=(14, 12), sharex=True, constrained_layout=True)
        else:
            fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(14, 10), sharex=True, constrained_layout=True)

        # Extract segment for plotting
        t_seg = time[start_idx:end_idx]
        pitch_seg = pitch[start_idx:end_idx]
        pitch_rate_seg = pitch_rate[start_idx:end_idx]
        joy_seg = joy[start_idx:end_idx]

        if has_depth:
            depth_seg = depth[start_idx:end_idx]
            depth_change = depth_seg[-1] - depth_seg[0]

        # Plot 1: Pitch response
        ax1.plot(t_seg, pitch_seg, 'b-', linewidth=2, label='Actual Pitch')
        ax1.plot(t_seg, result['y_pred'] + result['y0'], 'r--', linewidth=2,
                label=f'First-Order Fit (τ={result["tau"]:.3f}s)')
        ax1.axhline(y=result['y_final'], color='g', linestyle=':',
                   label=f'Final Value ({result["y_final"]:.2f}°)')
        ax1.set_ylabel('Pitch Angle (deg)', fontsize=12, fontweight='bold')

        # Add depth PID status to title
        pid_status = " [DEPTH PID ACTIVE]" if depth_pid_was_active else ""
        ax1.set_title(f'Step Response {i+1} - Direction: {direction.upper()}{pid_status}\n'
                     f'Time Constant τ = {result["tau"]:.3f}s, '
                     f'Gain K = {result["K"]:.2f}°/cmd, R² = {result["R2"]:.4f}',
                     fontsize=13, fontweight='bold')
        ax1.grid(True, alpha=0.3)
        ax1.legend(loc='best')

        # Plot 2: Pitch rate (angular velocity)
        ax2.plot(t_seg, pitch_rate_seg, 'g-', linewidth=2, label='Pitch Rate (from IMU)')
        ax2.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
        ax2.set_ylabel('Pitch Rate (deg/s)', fontsize=12, fontweight='bold')
        ax2.grid(True, alpha=0.3)
        ax2.legend(loc='best')

        # Calculate and display max pitch rate
        max_pitch_rate = np.max(np.abs(pitch_rate_seg))
        ax2.text(0.98, 0.95, f'Max Rate: {max_pitch_rate:.2f} deg/s',
                transform=ax2.transAxes, fontsize=10,
                verticalalignment='top', horizontalalignment='right',
                bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))

        # Plot 3: Depth (if available)
        if has_depth:
            ax3.plot(t_seg, depth_seg, 'm-', linewidth=2, label='Depth')
            ax3.set_ylabel('Depth (m)', fontsize=12, fontweight='bold')
            ax3.invert_yaxis()  # Invert so increasing depth goes down
            ax3.grid(True, alpha=0.3)
            ax3.legend(loc='best')

            # Add text annotation showing depth change
            # Depth decrease (negative) = climbing
            if depth_change < -MIN_DEPTH_CHANGE:
                status = f'CLIMBING ↑ ({-depth_change:.2f}m)'
                color = 'green'
                bgcolor = 'lightgreen'
            elif depth_change > MIN_DEPTH_CHANGE:
                status = f'DESCENDING ↓ ({depth_change:.2f}m)'
                color = 'red'
                bgcolor = 'lightcoral'
            else:
                # This shouldn't appear since we filter these out now
                status = f'LEVEL (~{depth_change:.2f}m)'
                color = 'blue'
                bgcolor = 'lightblue'

            ax3.text(0.02, 0.95, status, transform=ax3.transAxes,
                    fontsize=11, fontweight='bold', color=color,
                    bbox=dict(boxstyle='round', facecolor=bgcolor, alpha=0.7),
                    verticalalignment='top')

            ax_joy = ax4
        else:
            ax_joy = ax3

        # Plot N: Joystick input
        ax_joy.plot(t_seg, joy_seg, 'r-', linewidth=2, label='Joystick Command')
        ax_joy.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
        ax_joy.set_ylabel('Joystick Pitch', fontsize=12, fontweight='bold')
        ax_joy.set_xlabel('Time (s)', fontsize=12, fontweight='bold')
        ax_joy.set_ylim([-1.1, 1.1])
        ax_joy.grid(True, alpha=0.3)
        ax_joy.legend(loc='best')

        # plt.tight_layout()  # Not needed with constrained_layout=True
        output_path = os.path.join(output_dir, f'step_response_{i+1}_{direction}.png')
        plt.savefig(output_path, dpi=300, bbox_inches='tight')
        print(f"Saved: {output_path}")
        plt.close()

        # Print results
        pid_marker = " [DEPTH PID ACTIVE]" if depth_pid_was_active else ""
        print(f"\n  Step {i+1} ({direction}){pid_marker}:")
        print(f"    Time constant (τ): {result['tau']:.3f} seconds")
        print(f"    Gain (K): {result['K']:.2f} deg/command")
        print(f"    Settling time (95%): {result['t_settling']:.3f} seconds")
        print(f"    R² (fit quality): {result['R2']:.4f}")
        print(f"    Initial pitch: {result['y0']:.2f}°")
        print(f"    Final pitch: {result['y_final']:.2f}°")
        print(f"    Max pitch rate: {max_pitch_rate:.2f} deg/s")
        if depth_pid_was_active:
            print(f"    ⚠️  Depth PID was active - pitch authority overcame depth control")
        if has_depth:
            status_text = 'CLIMBING' if depth_change < -MIN_DEPTH_CHANGE else 'DESCENDING' if depth_change > MIN_DEPTH_CHANGE else 'LEVEL'
            print(f"    Depth change: {depth_change:.2f}m ({status_text})")
            if IMU_FLIPPED:
                # Verify sign consistency
                avg_joy_final = np.mean(joy_seg)
                expected_sign = "depth decrease" if avg_joy_final > 0 else "depth increase"
                actual_sign = "depth decrease" if depth_change < 0 else "depth increase"
                print(f"    Sign check: Joy={avg_joy_final:.2f} expects {expected_sign}, got {actual_sign} {'✓' if expected_sign == actual_sign else '✗'}")

    # Summary statistics
    if results:
        tau_values = [r['tau'] for r in results]
        K_values = [r['K'] for r in results]

        # Separate statistics for depth PID cases
        tau_no_pid = [r['tau'] for r in results if not r['depth_pid_active']]
        K_no_pid = [r['K'] for r in results if not r['depth_pid_active']]
        tau_with_pid = [r['tau'] for r in results_with_depth_pid]
        K_with_pid = [r['K'] for r in results_with_depth_pid]

        print("\n" + "="*70)
        print("SUMMARY STATISTICS")
        print("="*70)
        print(f"Number of valid step responses: {len(results)}")
        print(f"  Without depth PID: {len(tau_no_pid)}")
        print(f"  With depth PID active: {len(results_with_depth_pid)}")

        print(f"\nTime Constant (τ) - ALL DATA:")
        print(f"  Mean: {np.mean(tau_values):.3f} seconds")
        print(f"  Std Dev: {np.std(tau_values):.3f} seconds")
        print(f"  Min: {np.min(tau_values):.3f} seconds")
        print(f"  Max: {np.max(tau_values):.3f} seconds")

        if tau_no_pid:
            print(f"\nTime Constant (τ) - WITHOUT Depth PID:")
            print(f"  Mean: {np.mean(tau_no_pid):.3f} seconds")
            print(f"  Std Dev: {np.std(tau_no_pid):.3f} seconds")

        if tau_with_pid:
            print(f"\nTime Constant (τ) - WITH Depth PID Active:")
            print(f"  Mean: {np.mean(tau_with_pid):.3f} seconds")
            print(f"  Std Dev: {np.std(tau_with_pid):.3f} seconds")
            print(f"  ⚠️  Note: Pitch authority overcame depth control in these cases")

        print(f"\nSteady-State Gain (K) - ALL DATA:")
        print(f"  Mean: {np.mean(K_values):.2f} deg/command")
        print(f"  Std Dev: {np.std(K_values):.2f} deg/command")
        print(f"  Min: {np.min(K_values):.2f} deg/command")
        print(f"  Max: {np.max(K_values):.2f} deg/command")

        if K_no_pid:
            print(f"\nSteady-State Gain (K) - WITHOUT Depth PID:")
            print(f"  Mean: {np.mean(K_no_pid):.2f} deg/command")
            print(f"  Std Dev: {np.std(K_no_pid):.2f} deg/command")

        if K_with_pid:
            print(f"\nSteady-State Gain (K) - WITH Depth PID Active:")
            print(f"  Mean: {np.mean(K_with_pid):.2f} deg/command")
            print(f"  Std Dev: {np.std(K_with_pid):.2f} deg/command")

        print("="*70)

        # Save summary to file
        summary_path = os.path.join(output_dir, 'time_constant_summary.txt')
        with open(summary_path, 'w') as f:
            f.write("PITCH DYNAMICS - TIME CONSTANT ANALYSIS\n")
            f.write("="*70 + "\n\n")
            f.write(f"Analysis Date: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"Number of step responses analyzed: {len(results)}\n")
            f.write(f"  Without depth PID: {len(tau_no_pid)}\n")
            f.write(f"  With depth PID active: {len(results_with_depth_pid)}\n\n")

            f.write("Time Constant (τ) - ALL DATA:\n")
            f.write(f"  Mean: {np.mean(tau_values):.3f} seconds\n")
            f.write(f"  Std Dev: {np.std(tau_values):.3f} seconds\n")
            f.write(f"  Min: {np.min(tau_values):.3f} seconds\n")
            f.write(f"  Max: {np.max(tau_values):.3f} seconds\n\n")

            if tau_no_pid:
                f.write("Time Constant (τ) - WITHOUT Depth PID:\n")
                f.write(f"  Mean: {np.mean(tau_no_pid):.3f} seconds\n")
                f.write(f"  Std Dev: {np.std(tau_no_pid):.3f} seconds\n\n")

            if tau_with_pid:
                f.write("Time Constant (τ) - WITH Depth PID Active:\n")
                f.write(f"  Mean: {np.mean(tau_with_pid):.3f} seconds\n")
                f.write(f"  Std Dev: {np.std(tau_with_pid):.3f} seconds\n")
                f.write("  Note: Pitch authority overcame depth control\n\n")

            f.write("Steady-State Gain (K) - ALL DATA:\n")
            f.write(f"  Mean: {np.mean(K_values):.2f} deg/command\n")
            f.write(f"  Std Dev: {np.std(K_values):.2f} deg/command\n")
            f.write(f"  Min: {np.min(K_values):.2f} deg/command\n")
            f.write(f"  Max: {np.max(K_values):.2f} deg/command\n\n")

            if K_no_pid:
                f.write("Steady-State Gain (K) - WITHOUT Depth PID:\n")
                f.write(f"  Mean: {np.mean(K_no_pid):.2f} deg/command\n")
                f.write(f"  Std Dev: {np.std(K_no_pid):.2f} deg/command\n\n")

            if K_with_pid:
                f.write("Steady-State Gain (K) - WITH Depth PID Active:\n")
                f.write(f"  Mean: {np.mean(K_with_pid):.2f} deg/command\n")
                f.write(f"  Std Dev: {np.std(K_with_pid):.2f} deg/command\n\n")

            f.write("\nIndividual Step Responses:\n")
            for result in results:
                pid_marker = " [DEPTH PID ACTIVE]" if result['depth_pid_active'] else ""
                f.write(f"\n  Step {result['step_index']}{pid_marker}:\n")
                f.write(f"    τ = {result['tau']:.3f}s\n")
                f.write(f"    K = {result['K']:.2f} deg/cmd\n")
                f.write(f"    R² = {result['R2']:.4f}\n")
                f.write(f"    Settling time = {result['t_settling']:.3f}s\n")

        print(f"\nSaved summary to: {summary_path}")

    return results


def main():
    parser = argparse.ArgumentParser(
        description="Analyze pitch dynamics and calculate time constant from ROS2 bag",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Example usage:
    python3 analyze_pitch_dynamics.py ~/ROSBAGS/rosbag_20241102_143000
    python3 analyze_pitch_dynamics.py ~/ROSBAGS/rosbag_20241102_143000 --output ./results
        """
    )
    parser.add_argument('bag_path', type=str, help='Path to ROS2 bag directory')
    parser.add_argument('--output', type=str, default=None,
                       help='Output directory for plots (default: same as bag)')
    parser.add_argument('--min-duration', type=float, default=MIN_STEP_DURATION,
                       help=f'Minimum step duration in seconds (default: {MIN_STEP_DURATION})')
    parser.add_argument('--threshold', type=float, default=MAX_JOYSTICK_THRESHOLD,
                       help=f'Joystick threshold for step detection (default: {MAX_JOYSTICK_THRESHOLD})')

    args = parser.parse_args()

    # Print configuration
    print("\n" + "="*70)
    print("PITCH DYNAMICS ANALYSIS - CONFIGURATION")
    print("="*70)
    print(f"IMU Orientation: {'FLIPPED' if IMU_FLIPPED else 'NORMAL'}")
    if IMU_FLIPPED:
        print("  → Negative pitch = Pitch-Up (should decrease depth)")
        print("  → Positive pitch = Pitch-Down (should increase depth)")
    else:
        print("  → Positive pitch = Pitch-Up (should decrease depth)")
        print("  → Negative pitch = Pitch-Down (should increase depth)")
    print(f"Joystick Threshold: ≥{args.threshold*100:.0f}% ({args.threshold})")
    print(f"Minimum Step Duration: {args.min_duration}s")
    print(f"Minimum Depth Change: {MIN_DEPTH_CHANGE}m (filters LEVEL maneuvers)")
    print(f"Depth PID Cases: {'INCLUDED' if INCLUDE_DEPTH_PID_CASES else 'EXCLUDED'}")
    if INCLUDE_DEPTH_PID_CASES:
        print("  → Analyzing cases where pitch authority overcame depth control")
    print("="*70 + "\n")

    # Set up output directory
    if args.output:
        # Use absolute path for user-provided output
        output_dir = os.path.abspath(args.output)
    else:
        # If bag_path is a directory, use it; otherwise use the bag file's parent directory.
        if os.path.isdir(args.bag_path):
            base_dir = args.bag_path
        else:
            # If user passed a file (e.g., .db3), use its directory. Fall back to cwd if dirname empty.
            base_dir = os.path.dirname(os.path.abspath(args.bag_path)) or os.getcwd()
        output_dir = os.path.join(base_dir, 'pitch_analysis')

    os.makedirs(output_dir, exist_ok=True)
    print(f"\nOutput directory: {output_dir}")

    # Extract data from bag
    df = extract_bag_data(args.bag_path)
    if df is None:
        print("Failed to extract data from bag")
        return 1

    # Save aligned data
    csv_path = os.path.join(output_dir, 'aligned_pitch_data.csv')
    df.to_csv(csv_path, index=False)
    print(f"\nSaved aligned data to: {csv_path}")

    # Plot overview
    print("\nGenerating overview plots...")
    plot_overview(df, output_dir)

    # Detect step inputs
    print("\nDetecting step inputs...")
    step_inputs = detect_step_inputs(df, min_duration=args.min_duration,
                                    threshold=args.threshold)

    if not step_inputs:
        print("\nNo step inputs detected. Try adjusting --min-duration or --threshold")
        return 1

    # Analyze step responses
    print("\nAnalyzing step responses...")
    results = plot_step_response(df, step_inputs, output_dir)

    if not results:
        print("\nNo valid step responses could be fitted")
        return 1

    print(f"\n{'='*60}")
    print("Analysis complete!")
    print(f"Results saved to: {output_dir}")
    print(f"{'='*60}\n")

    return 0


if __name__ == "__main__":
    exit(main())
