#!/usr/bin/env python3
"""
Python script to visualize pitch and depth data during AI depth control periods.

This script creates publishable-quality plots showing vehicle behavior
when AI depth control is enabled and obstacles are detected.

Usage:
    python3 plot_pitch_depth_analysis.py /path/to/bag_directory
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
import os
import sys
import glob
from pathlib import Path

def load_csv_data(bag_dir, bag_name):
    """Load CSV data from the bag directory."""
    data = {}

    # Find the CSV files
    csv_files = glob.glob(os.path.join(bag_dir, "*.csv"))

    for csv_file in csv_files:
        filename = os.path.basename(csv_file)
        # Extract the topic name from filename (remove bag name prefix and .csv)
        # Format: bagname_N_topicname.csv where N is a number like 0
        topic_part = filename.replace('.csv', '')
        # Remove the bag name prefix
        if topic_part.startswith(bag_name):
            remaining = topic_part[len(bag_name):].lstrip('_')
            # Remove leading numbers and underscore (like '0_')
            import re
            topic_name = re.sub(r'^\d+_', '', remaining)
        else:
            # Fallback
            parts = topic_part.split('_', 2)  # Split into at most 3 parts
            if len(parts) >= 3:
                topic_name = '_'.join(parts[2:])  # Skip bag name and number
            else:
                topic_name = topic_part

        try:
            df = pd.read_csv(csv_file)
            data[topic_name] = df
            print(f"Loaded {filename} as '{topic_name}' ({len(df)} rows)")
        except Exception as e:
            print(f"Warning: Could not load {filename}: {e}")

    return data

def find_ai_control_periods(ai_depth_df):
    """Find periods where AI depth control is enabled."""
    if ai_depth_df is None or 'ai_depth_enable' not in ai_depth_df.columns:
        print("Warning: No AI depth enable data found")
        return [], []

    # Convert string 'True'/'False' to boolean if needed
    if ai_depth_df['ai_depth_enable'].dtype == 'object':
        ai_depth_df = ai_depth_df.copy()
        ai_depth_df['ai_depth_enable'] = ai_depth_df['ai_depth_enable'].map({'True': True, 'False': False})

    ai_enabled_times = ai_depth_df.loc[ai_depth_df['ai_depth_enable'] == True, 'timestamp'].values

    if len(ai_enabled_times) == 0:
        print("No AI depth control periods found")
        return [], []

    # Find contiguous regions
    ai_enable_series = ai_depth_df['ai_depth_enable'].values
    ai_timestamps = ai_depth_df['timestamp'].values

    # Find transitions
    ai_diff = np.diff(np.concatenate([[False], ai_enable_series, [False]]))

    ai_starts = ai_timestamps[ai_diff[:-1] == 1]  # Rising edges
    ai_ends = ai_timestamps[ai_diff[1:] == -1]    # Falling edges

    print(f"Found {len(ai_starts)} AI control periods")
    for i, (start, end) in enumerate(zip(ai_starts, ai_ends)):
        duration = end - start
        print(".2f")

    return ai_starts, ai_ends

def create_plots(data, ai_starts, ai_ends, bag_name, output_dir):
    """Create the analysis plots."""

    # Extract dataframes
    depth_df = data.get('depth')
    desired_pitch_df = data.get('desired_pitch')
    set_pitch_df = data.get('set_pitch')
    set_depth_df = data.get('set_depth')
    imu_df = data.get('imu')
    out_packet_df = data.get('out_packet')

    # Find the earliest timestamp for relative time
    all_timestamps = []
    for df in [depth_df, desired_pitch_df, set_pitch_df, set_depth_df, imu_df, out_packet_df]:
        if df is not None and 'timestamp' in df.columns:
            all_timestamps.extend(df['timestamp'].values)
    
    if all_timestamps:
        experiment_start = min(all_timestamps)
        print(f"Experiment start time: {experiment_start}")
    else:
        experiment_start = 0
        print("Warning: No timestamp data found, using 0 as start time")

    # Plot 1: Depth with Desired Depth
    if depth_df is not None or set_depth_df is not None:
        fig1, ax1 = plt.subplots(figsize=(12, 6))
        
        # Plot actual depth
        if depth_df is not None:
            relative_time_depth = depth_df['timestamp'].values - experiment_start
            ax1.plot(relative_time_depth, depth_df['depth'].values, 'b-', linewidth=2, label='Actual Depth', alpha=0.8)
        
        # Plot desired depth
        if set_depth_df is not None:
            relative_time_set_depth = set_depth_df['timestamp'].values - experiment_start
            ax1.plot(relative_time_set_depth, set_depth_df['set_depth'].values, 'r--', linewidth=2, label='Desired Depth')
            
            # Highlight periods where desired depth jumps to zero (obstacle detection)
            desired_depth_values = set_depth_df['set_depth'].values
            zero_indices = np.where(desired_depth_values == 0)[0]
            
            if len(zero_indices) > 0:
                # Find contiguous blocks of zero desired depth
                diff = np.diff(np.concatenate([[False], desired_depth_values == 0, [False]]))
                zero_starts = np.where(diff == 1)[0]
                zero_ends = np.where(diff == -1)[0] - 1
                
                for start_idx, end_idx in zip(zero_starts, zero_ends):
                    start_time = relative_time_set_depth[start_idx]
                    end_time = relative_time_set_depth[end_idx]
                    ax1.axvspan(start_time, end_time, alpha=0.3, color='red', label='Obstacle Detected' if start_idx == zero_starts[0] else "")
        
        ax1.set_xlabel('Time (s)')
        ax1.set_ylabel('Depth (m)')
        ax1.set_title('Depth Control: Actual vs Desired Depth', fontsize=14, fontweight='bold')
        ax1.grid(True, alpha=0.3)
        ax1.legend()
        
        # Save depth plot
        depth_png_path = os.path.join(output_dir, f'{bag_name}_depth_analysis.png')
        fig1.savefig(depth_png_path, dpi=150, bbox_inches='tight')
        print(f"Saved depth plot: {depth_png_path}")
        plt.close(fig1)

    # Plot 2: Pitch with Desired Pitch
    if imu_df is not None or desired_pitch_df is not None or set_pitch_df is not None:
        fig2, ax2 = plt.subplots(figsize=(12, 6))
        
        # Plot actual pitch from IMU
        if imu_df is not None:
            from scipy.spatial.transform import Rotation as R
            
            quaternions = imu_df[['orientation_w', 'orientation_x', 'orientation_y', 'orientation_z']].values
            norms = np.linalg.norm(quaternions, axis=1)
            valid_mask = norms > 1e-6
            
            if np.any(valid_mask):
                valid_quaternions = quaternions[valid_mask]
                rotations = R.from_quat(valid_quaternions)
                euler_angles = rotations.as_euler('xyz', degrees=True)
                pitch_deg = euler_angles[:, 1]
                
                valid_timestamps = imu_df['timestamp'].values[valid_mask]
                relative_time_imu = valid_timestamps - experiment_start
                ax2.plot(relative_time_imu, pitch_deg, 'g-', linewidth=2, label='Actual Pitch', alpha=0.8)
        
        # Plot desired pitch
        if desired_pitch_df is not None:
            relative_time_desired_pitch = desired_pitch_df['timestamp'].values - experiment_start
            ax2.plot(relative_time_desired_pitch, desired_pitch_df['desired_pitch'].values, 'r--', linewidth=2, label='Desired Pitch')
        
        # Plot set pitch
        if set_pitch_df is not None:
            relative_time_set_pitch = set_pitch_df['timestamp'].values - experiment_start
            ax2.plot(relative_time_set_pitch, set_pitch_df['set_pitch'].values, 'orange-', linewidth=2, label='Set Pitch')
        
        ax2.set_xlabel('Time (s)')
        ax2.set_ylabel('Pitch (deg)')
        ax2.set_title('Pitch Control: Actual vs Desired Pitch', fontsize=14, fontweight='bold')
        ax2.grid(True, alpha=0.3)
        ax2.legend()
        
        # Save pitch plot
        pitch_png_path = os.path.join(output_dir, f'{bag_name}_pitch_analysis.png')
        fig2.savefig(pitch_png_path, dpi=150, bbox_inches='tight')
        print(f"Saved pitch plot: {pitch_png_path}")
        plt.close(fig2)

def print_summary(ai_starts, ai_ends, data):
    """Print summary statistics."""
    print("\nAI Depth Control Analysis Summary")
    print("=" * 50)

    if len(ai_starts) == 0:
        print("No AI depth control periods detected.")
        return

    print(f"Number of AI control periods: {len(ai_starts)}")

    # Calculate depth statistics during AI periods
    depth_df = data.get('depth')
    if depth_df is not None:
        print("\nDepth Statistics During AI Control:")
        print("-" * 40)

        for i, (start, end) in enumerate(zip(ai_starts, ai_ends)):
            # Find depth readings in this period
            mask = (depth_df['timestamp'] >= start) & (depth_df['timestamp'] <= end)
            period_depths = depth_df.loc[mask, 'depth']

            if len(period_depths) > 0:
                # Filter out outliers (depth > 10m or < 0m)
                valid_depths = period_depths[(period_depths >= 0) & (period_depths <= 10)]
                if len(valid_depths) > 0:
                    print(".3f")
                else:
                    print(f"Period {i+1}: No valid depth readings")

def main():
    if len(sys.argv) != 2:
        print("Usage: python3 plot_pitch_depth_analysis.py /path/to/bag_directory")
        sys.exit(1)

    bag_dir = sys.argv[1]

    if not os.path.isdir(bag_dir):
        print(f"Error: Directory {bag_dir} does not exist")
        sys.exit(1)

    # Extract bag name from directory
    bag_name = os.path.basename(bag_dir)

    print(f"Analyzing bag: {bag_name}")
    print(f"Directory: {bag_dir}")

    # Load data
    data = load_csv_data(bag_dir, bag_name)

    if not data:
        print("Error: No CSV files found in directory")
        sys.exit(1)

    # Find AI control periods
    ai_depth_df = data.get('ai_depth_enable')
    ai_starts, ai_ends = find_ai_control_periods(ai_depth_df)

    # Create plots
    create_plots(data, ai_starts, ai_ends, bag_name, bag_dir)

    # Print summary
    print_summary(ai_starts, ai_ends, data)

    print(f"\nAnalysis complete. Plots saved in {bag_dir}")

if __name__ == '__main__':
    main()