#!/usr/bin/env python3
"""
Quick Pitch Data Visualizer

Simple script to visualize pitch sysid experiment data and help identify step response regions.
Use this FIRST to understand your data before running the full characterization.

Usage:
    python3 quick_pitch_viz.py ~/ROSBAGS/pitch_sysid_.../pitch_sysid_..._.db3
"""

import rosbag2_py
import argparse
import pandas as pd
import numpy as np
import math
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from rclpy.serialization import deserialize_message
import os

from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

IMU_FLIPPED = True  # Adjust based on your IMU mounting


def quaternion_to_euler(x, y, z, w):
    """Convert quaternion to Euler angles."""
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)
    
    t2 = +2.0 * (w * y - z * x)
    t2 = max(-1.0, min(1.0, t2))
    pitch = math.asin(t2)
    
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)
    
    return roll, pitch, yaw


def extract_pitch_data(bag_path):
    """Extract pitch data from bag."""
    print(f"Opening bag: {bag_path}")
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions('', '')
    
    reader.open(storage_options, converter_options)
    
    imu_data = []
    setpoint_data = []
    
    start_time = None
    
    while reader.has_next():
        topic, data, t_stamp = reader.read_next()
        
        if start_time is None:
            start_time = t_stamp
        
        time_sec = (t_stamp - start_time) / 1e9
        
        if topic == '/imu':
            msg = deserialize_message(data, Imu)
            roll, pitch, yaw = quaternion_to_euler(
                msg.orientation.x, msg.orientation.y,
                msg.orientation.z, msg.orientation.w
            )
            
            if IMU_FLIPPED:
                pitch = -pitch
            
            imu_data.append({
                'Time': time_sec,
                'Pitch_deg': np.degrees(pitch),
                'Pitch_Rate_deg_s': -np.degrees(msg.angular_velocity.y) if IMU_FLIPPED else np.degrees(msg.angular_velocity.y),
            })
        
        elif topic == '/set_pitch':
            try:
                msg = deserialize_message(data, Float32)
                setpoint_data.append({
                    'Time': time_sec,
                    'Setpoint_deg': float(msg.data),
                })
            except:
                pass
    
    df = pd.DataFrame(imu_data).sort_values(by='Time')
    
    if setpoint_data:
        sp_df = pd.DataFrame(setpoint_data).sort_values(by='Time')
        df = pd.merge_asof(df, sp_df, on='Time', direction='nearest', tolerance=1.0)
    else:
        df['Setpoint_deg'] = np.nan
    
    return df


def visualize_data(df, output_path=None):
    """Create visualization of pitch data."""
    fig = plt.figure(figsize=(16, 10), constrained_layout=True)
    gs = GridSpec(3, 1, figure=fig, height_ratios=[2, 2, 1])
    
    time = df['Time'].values
    pitch = df['Pitch_deg'].values
    pitch_rate = df['Pitch_Rate_deg_s'].values
    
    # Plot 1: Pitch angle
    ax1 = fig.add_subplot(gs[0])
    ax1.plot(time, pitch, 'b-', linewidth=2, label='Pitch Angle')
    
    if 'Setpoint_deg' in df.columns and not df['Setpoint_deg'].isna().all():
        setpoint = df['Setpoint_deg'].values
        ax1.plot(time, setpoint, 'r--', linewidth=2, alpha=0.7, label='Setpoint')
    
    ax1.set_ylabel('Pitch Angle (deg)', fontsize=12, fontweight='bold')
    ax1.set_title(f'Pitch System ID Data Overview\n'
                 f'Duration: {time[-1]:.1f}s, Range: {pitch.min():.1f}° to {pitch.max():.1f}°',
                 fontsize=14, fontweight='bold')
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc='best')
    
    # Add statistics
    textstr = f'Mean: {np.mean(pitch):.1f}°\nStd: {np.std(pitch):.1f}°\nRange: {pitch.max() - pitch.min():.1f}°'
    ax1.text(0.02, 0.98, textstr, transform=ax1.transAxes, fontsize=10,
            verticalalignment='top', bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.7))
    
    # Plot 2: Pitch rate
    ax2 = fig.add_subplot(gs[1], sharex=ax1)
    ax2.plot(time, pitch_rate, 'g-', linewidth=1.5, label='Pitch Rate')
    ax2.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
    ax2.set_ylabel('Pitch Rate (deg/s)', fontsize=12, fontweight='bold')
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc='best')
    
    # Highlight regions with significant pitch rate
    pitch_rate_threshold = 1.0
    active = np.abs(pitch_rate) > pitch_rate_threshold
    ax2.fill_between(time, ax2.get_ylim()[0], ax2.get_ylim()[1], 
                     where=active, alpha=0.2, color='yellow', label='Active pitching')
    
    # Plot 3: Histogram of pitch angles
    ax3 = fig.add_subplot(gs[2])
    ax3.hist(pitch, bins=50, color='blue', alpha=0.7, edgecolor='black')
    ax3.set_xlabel('Pitch Angle (deg)', fontsize=12, fontweight='bold')
    ax3.set_ylabel('Count', fontsize=12, fontweight='bold')
    ax3.set_title('Pitch Angle Distribution', fontweight='bold')
    ax3.grid(True, alpha=0.3, axis='y')
    
    if output_path:
        plt.savefig(output_path, dpi=300, bbox_inches='tight')
        print(f"Saved plot: {output_path}")
    else:
        plt.show()
    
    plt.close()


def print_summary(df):
    """Print summary statistics."""
    pitch = df['Pitch_deg'].values
    pitch_rate = df['Pitch_Rate_deg_s'].values
    time = df['Time'].values
    
    print("\n" + "="*70)
    print("DATA SUMMARY")
    print("="*70)
    print(f"Duration: {time[-1] - time[0]:.2f} seconds")
    print(f"Samples: {len(df)}")
    print(f"Sample rate: ~{len(df) / (time[-1] - time[0]):.1f} Hz")
    print()
    print(f"Pitch Angle:")
    print(f"  Min: {pitch.min():.2f}°")
    print(f"  Max: {pitch.max():.2f}°")
    print(f"  Mean: {np.mean(pitch):.2f}°")
    print(f"  Std: {np.std(pitch):.2f}°")
    print(f"  Range: {pitch.max() - pitch.min():.2f}°")
    print()
    print(f"Pitch Rate:")
    print(f"  Min: {pitch_rate.min():.2f} deg/s")
    print(f"  Max: {pitch_rate.max():.2f} deg/s")
    print(f"  Mean: {np.mean(pitch_rate):.2f} deg/s")
    print(f"  Std: {np.std(pitch_rate):.2f} deg/s")
    print()
    
    # Detect potential step responses
    pitch_diff = np.abs(np.diff(pitch))
    large_changes = np.where(pitch_diff > 1.0)[0]
    
    if len(large_changes) > 0:
        print(f"Detected {len(large_changes)} significant pitch changes (>1.0°)")
        print()
        print("Potential step response regions (look for these in the plot):")
        
        # Group nearby changes
        groups = []
        current_group = [large_changes[0]]
        
        for i in range(1, len(large_changes)):
            if large_changes[i] - large_changes[i-1] < 50:  # Within 50 samples
                current_group.append(large_changes[i])
            else:
                groups.append(current_group)
                current_group = [large_changes[i]]
        groups.append(current_group)
        
        for i, group in enumerate(groups):
            start_idx = group[0]
            end_idx = group[-1] + 100  # Look ahead
            if end_idx >= len(time):
                end_idx = len(time) - 1
            
            start_time = time[start_idx]
            end_time = time[end_idx]
            start_pitch = pitch[start_idx]
            end_pitch = pitch[min(start_idx + 50, len(pitch)-1)]
            
            print(f"  Region {i+1}: t={start_time:.1f}s to {end_time:.1f}s "
                  f"(pitch: {start_pitch:.1f}° → {end_pitch:.1f}°, "
                  f"Δ={end_pitch - start_pitch:.1f}°)")
    
    print("="*70)
    print()
    print("NEXT STEPS:")
    print("1. Review the plot to identify step response regions")
    print("2. Note the time ranges where pitch changes significantly")
    print("3. Run the full characterization script:")
    print("   python3 characterize_pitch_sysid.py <bag_path> --min-step-duration 8")
    print("="*70)


def main():
    parser = argparse.ArgumentParser(
        description="Quick visualization of pitch sysid experiment data"
    )
    parser.add_argument('bag_path', type=str, help='Path to ROS2 bag (.db3)')
    parser.add_argument('--output', type=str, default=None,
                       help='Save plot to file instead of displaying')
    
    args = parser.parse_args()
    
    # Extract data
    df = extract_pitch_data(args.bag_path)
    
    if df is None or len(df) == 0:
        print("No data extracted!")
        return 1
    
    # Print summary
    print_summary(df)
    
    # Create visualization
    if args.output:
        output_path = args.output
    else:
        bag_dir = os.path.dirname(args.bag_path) if os.path.isfile(args.bag_path) else args.bag_path
        output_path = os.path.join(bag_dir, 'pitch_quick_viz.png')
    
    visualize_data(df, output_path)
    
    return 0


if __name__ == '__main__':
    exit(main())
