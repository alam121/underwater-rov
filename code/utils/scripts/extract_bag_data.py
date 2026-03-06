#!/usr/bin/env python3
"""
Extract and align data from ROS2 bag files for MATLAB plotting.

This script reads a ROS2 bag file and extracts time-series data from relevant topics,
saving them as CSV files with timestamps for easy import into MATLAB.

Usage:
    python3 extract_bag_data.py /path/to/bag.db3
"""

import rosbag2_py
import argparse
import sys
import os
import csv
from pathlib import Path
import numpy as np
import pandas as pd
from scipy import interpolate
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def extract_data_from_bag(bag_path):
    """Extract data from bag and save to CSV files."""
    print(f"Extracting data from bag: {bag_path}")

    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions('', '')

    try:
        reader.open(storage_options, converter_options)
    except Exception as e:
        print(f"Error opening rosbag: {e}")
        return False

    # Get topic types for deserialization
    topic_types = reader.get_all_topics_and_types()
    type_dict = {topic.name: topic.type for topic in topic_types}
    message_classes = {}
    for topic_name, type_name in type_dict.items():
        try:
            message_classes[topic_name] = get_message(type_name)
        except Exception as e:
            print(f"Warning: Could not get message class for {topic_name} ({type_name}): {e}")
            message_classes[topic_name] = None

    # Get bag directory for output files
    bag_dir = os.path.dirname(bag_path)
    bag_name = Path(bag_path).stem

    # Data storage: topic -> list of (timestamp, data_dict)
    data = {}

    while reader.has_next():
        topic, msg, timestamp = reader.read_next()
        timestamp_sec = timestamp / 1e9  # Convert nanoseconds to seconds

        if topic not in data:
            data[topic] = []

        # Deserialize the message
        if message_classes.get(topic):
            try:
                deserialized_msg = deserialize_message(msg, message_classes[topic])
            except Exception as e:
                print(f"Error deserializing message for {topic}: {e}")
                continue
        else:
            continue  # Skip topics we can't deserialize

        # Parse message based on topic
        data_dict = parse_message(deserialized_msg, topic)
        if data_dict is not None:
            data[topic].append((timestamp_sec, data_dict))

    # Save each topic's data to CSV
    for topic, records in data.items():
        if not records:
            continue

        # Create filename
        safe_topic = topic.replace('/', '_').lstrip('_')
        csv_path = os.path.join(bag_dir, f"{bag_name}_{safe_topic}.csv")

        # Get all keys from first record
        sample_data = records[0][1]
        fieldnames = ['timestamp'] + list(sample_data.keys())

        with open(csv_path, 'w', newline='') as csvfile:
            writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
            writer.writeheader()

            for timestamp, data_dict in records:
                row = {'timestamp': timestamp}
                row.update(data_dict)
                writer.writerow(row)

        print(f"Saved {len(records)} records for {topic} to {csv_path}")

    # Create aligned dataset
    create_aligned_dataset(data, bag_dir, bag_name)

    print("Data extraction complete.")
    return True


def create_aligned_dataset(data, bag_dir, bag_name):
    """Create a single aligned CSV file with all data interpolated to a common time grid."""
    print("Creating aligned dataset...")

    # Convert data to pandas DataFrames
    dfs = {}
    for topic, records in data.items():
        if not records:
            continue
        
        timestamps = [r[0] for r in records]
        data_records = [r[1] for r in records]
        df = pd.DataFrame(data_records)
        df['timestamp'] = timestamps
        df = df.set_index('timestamp')
        
        safe_topic = topic.replace('/', '_').lstrip('_')
        dfs[safe_topic] = df

    if not dfs:
        print("No data to align.")
        return

    # Find common time range
    all_timestamps = []
    for df in dfs.values():
        all_timestamps.extend(df.index)
    
    if not all_timestamps:
        print("No timestamps found.")
        return
    
    start_time = min(all_timestamps)
    end_time = max(all_timestamps)
    
    # Create common time grid (100Hz sampling)
    common_time = np.arange(start_time, end_time, 0.01)  # 10ms intervals
    
    print(f"Aligning data to common time grid: {len(common_time)} points from {start_time:.3f} to {end_time:.3f} seconds")

    # Interpolate each DataFrame to common time grid
    aligned_data = {'timestamp': common_time}
    
    for topic_name, df in dfs.items():
        print(f"Aligning {topic_name} ({len(df)} points)...")
        
        for col in df.columns:
            if col == 'timestamp':
                continue
                
            # Get data points
            times = df.index.values
            values = df[col].values
            
            # Remove NaN values for interpolation
            valid_mask = ~np.isnan(values)
            if np.sum(valid_mask) < 2:
                # Not enough valid points for interpolation
                aligned_data[f"{topic_name}_{col}"] = np.full(len(common_time), np.nan)
                continue
            
            valid_times = times[valid_mask]
            valid_values = values[valid_mask]
            
            # Interpolate to common time grid
            try:
                interp_func = interpolate.interp1d(valid_times, valid_values, 
                                                 kind='linear', bounds_error=False, 
                                                 fill_value=np.nan)
                aligned_values = interp_func(common_time)
                aligned_data[f"{topic_name}_{col}"] = aligned_values
            except Exception as e:
                print(f"Warning: Could not interpolate {topic_name}_{col}: {e}")
                aligned_data[f"{topic_name}_{col}"] = np.full(len(common_time), np.nan)

    # Create aligned DataFrame
    aligned_df = pd.DataFrame(aligned_data)
    
    # Save aligned dataset
    aligned_csv_path = os.path.join(bag_dir, f"{bag_name}_aligned.csv")
    aligned_df.to_csv(aligned_csv_path, index=False)
    print(f"Saved aligned dataset with {len(aligned_df)} rows and {len(aligned_df.columns)} columns to {aligned_csv_path}")


def parse_message(msg, topic):
    """Parse ROS message and return dict of data."""
    try:
        if topic == '/depth':
            # Filter out depth outliers (> 10m or < 0m)
            if msg.data > 10.0 or msg.data < 0.0:
                return None
            return {'depth': msg.data}
        elif topic == '/desired_pitch':
            return {'desired_pitch': msg.data}
        elif topic == '/dvl_altitude':
            return {'dvl_altitude': msg.data}
        elif topic == '/dvl_status':
            return {'dvl_status': msg.data}
        elif topic == '/imu':
            return {
                'accel_x': msg.linear_acceleration.x,
                'accel_y': msg.linear_acceleration.y,
                'accel_z': msg.linear_acceleration.z,
                'gyro_x': msg.angular_velocity.x,
                'gyro_y': msg.angular_velocity.y,
                'gyro_z': msg.angular_velocity.z,
                'orientation_x': msg.orientation.x,
                'orientation_y': msg.orientation.y,
                'orientation_z': msg.orientation.z,
                'orientation_w': msg.orientation.w
            }
        elif topic == '/dvl_velocity':
            return {
                'linear_x': msg.linear.x,
                'linear_y': msg.linear.y,
                'linear_z': msg.linear.z,
                'angular_x': msg.angular.x,
                'angular_y': msg.angular.y,
                'angular_z': msg.angular.z
            }
        elif topic == '/dvl_dr_pose':
            return {
                'pose_x': msg.pose.position.x,
                'pose_y': msg.pose.position.y,
                'pose_z': msg.pose.position.z,
                'orientation_x': msg.pose.orientation.x,
                'orientation_y': msg.pose.orientation.y,
                'orientation_z': msg.pose.orientation.z,
                'orientation_w': msg.pose.orientation.w
            }
        elif topic == '/set_depth':
            return {'set_depth': msg.data}
        elif topic == '/set_pitch':
            return {'set_pitch': msg.data}
        elif topic == '/set_roll_angle':
            return {'set_roll_angle': msg.data}
        elif topic == '/set_yaw':
            return {'set_yaw': msg.data}
        elif topic == '/ai_depth_enable':
            return {'ai_depth_enable': msg.data}
        elif topic == '/depth_pid_active':
            return {'depth_pid_active': msg.data}
        elif topic == '/roll_pid_active':
            return {'roll_pid_active': msg.data}
        elif topic == '/yaw_pid_active':
            return {'yaw_pid_active': msg.data}
        elif topic == '/joy/buttons_mask':
            return {'joy_buttons_mask': msg.data}
        elif topic == '/depth_pid_values':
            return {'p': msg.data[0], 'i': msg.data[1], 'd': msg.data[2]} if len(msg.data) >= 3 else {}
        elif topic == '/pitch_pid_values':
            return {'p': msg.data[0], 'i': msg.data[1], 'd': msg.data[2]} if len(msg.data) >= 3 else {}
        elif topic == '/roll_pid_values':
            return {'p': msg.data[0], 'i': msg.data[1], 'd': msg.data[2]} if len(msg.data) >= 3 else {}
        elif topic == '/yaw_pid_values':
            return {'p': msg.data[0], 'i': msg.data[1], 'd': msg.data[2]} if len(msg.data) >= 3 else {}
        elif topic == '/joy':
            # Extract first few axes and buttons
            axes = msg.axes[:4] if len(msg.axes) >= 4 else msg.axes + [0]*(4-len(msg.axes))
            buttons = msg.buttons[:4] if len(msg.buttons) >= 4 else msg.buttons + [0]*(4-len(msg.buttons))
            return {
                'joy_axes_0': axes[0], 'joy_axes_1': axes[1], 'joy_axes_2': axes[2], 'joy_axes_3': axes[3],
                'joy_buttons_0': buttons[0], 'joy_buttons_1': buttons[1], 'joy_buttons_2': buttons[2], 'joy_buttons_3': buttons[3]
            }
        elif topic == '/out_packet':
            # Filter out invalid depth data (depth > 1000cm = 10m or depth < 0cm)
            if msg.depth > 1000 or msg.depth < 0:
                return None
            return {
                'header': msg.header,
                'version': msg.version,
                'ax': msg.ax,
                'ay': msg.ay,
                'az': msg.az,
                'wx': msg.wx,
                'wy': msg.wy,
                'wz': msg.wz,
                'q1': msg.q1,
                'q2': msg.q2,
                'q3': msg.q3,
                'q4': msg.q4,
                'depth': msg.depth,
                'temperature': msg.temperature,
                'ping_distance_mm': msg.ping_distance_mm,
                'ping_confidence': msg.ping_confidence,
                'leak': msg.leak,
                'dvl_vx_mmps': msg.dvl_vx_mmps,
                'dvl_vy_mmps': msg.dvl_vy_mmps,
                'dvl_vz_mmps': msg.dvl_vz_mmps,
                'dvl_altitude': msg.dvl_altitude,
                'dvl_fom': msg.dvl_fom,
                'dvl_valid': msg.dvl_valid,
                'dvl_status': msg.dvl_status,
                'dvl_time_ms': msg.dvl_time_ms,
                'dr_x_cm': msg.dr_x_cm,
                'dr_y_cm': msg.dr_y_cm,
                'dr_z_cm': msg.dr_z_cm,
                'dr_roll_cdeg': msg.dr_roll_cdeg,
                'dr_pitch_cdeg': msg.dr_pitch_cdeg,
                'dr_yaw_cdeg': msg.dr_yaw_cdeg,
                'dr_time_ms': msg.dr_time_ms,
                'desired_pitch_cmd': msg.desired_pitch_cmd,
                'checksum': msg.checksum
            }
        else:
            # Skip other topics like images, logs, etc.
            return None
    except Exception as e:
        print(f"Error parsing message for {topic}: {e}")
        return None


def main():
    parser = argparse.ArgumentParser(
        description="Extract data from ROS2 bag files for MATLAB plotting",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
    python3 extract_bag_data.py ~/ROSBAGS/rosbag_20251111_153627/rosbag_20251111_153627_0.db3

This will create CSV files in the same directory as the bag file,
one for each topic with timestamped data.
        """
    )
    parser.add_argument('bag_path', type=str, help='Path to ROS2 bag file (.db3)')

    args = parser.parse_args()

    if not os.path.isfile(args.bag_path):
        print(f"Error: Bag file not found: {args.bag_path}")
        return 1

    success = extract_data_from_bag(args.bag_path)
    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())