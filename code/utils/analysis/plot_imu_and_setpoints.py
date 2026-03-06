#!/usr/bin/env python3
"""
Plot IMU angles and setpoints from a ROS2 bag.

Creates three plots (pitch, roll, depth) and saves them under
<bag_path>/plots/ as PNG files.

Usage:
    python3 plot_imu_and_setpoints.py /path/to/rosbag_dir
    python3 plot_imu_and_setpoints.py /path/to/rosbag_dir --output ./myplots

The script looks for the following topics (if available):
  - IMU: /imu (sensor_msgs/Imu)
  - Depth: any topic with message type containing 'Depth'
  - Setpoints: /set_pitch, /set_roll_angle, /set_depth (std_msgs/Float32)
  - Desired topics: /desired_pitch, /desired_roll, /desired_depth (std_msgs/Float32)

If setpoint or desired topics aren't present they are simply omitted from that plot.
"""
import os
import argparse
import math
from datetime import datetime

import rosbag2_py
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message

try:
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Float32
    from geometry_msgs.msg import Twist
except Exception:
    # If ROS msgs are not importable at analysis time, we'll still attempt to run
    Imu = None
    Float32 = None
    Twist = None


IMU_TOPIC = '/imu'
DEFAULT_SETPOINT_TOPICS = ['/set_pitch', '/set_roll_angle', '/set_depth']
DEFAULT_DESIRED_TOPICS = ['/desired_pitch', '/desired_roll', '/desired_depth']


def quaternion_to_euler(x, y, z, w):
    # returns roll, pitch, yaw in radians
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


def read_bag(bag_path):
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions('', '')

    try:
        reader.open(storage_options, converter_options)
    except Exception as e:
        print(f"Error opening rosbag: {e}")
        return None

    topic_types = reader.get_all_topics_and_types()
    type_map = {t.name: t.type for t in topic_types}

    # Build list of topics to read
    topics_to_read = [IMU_TOPIC]

    # depth-like topics
    depth_topics = [t.name for t in topic_types if 'Depth' in t.type]
    topics_to_read += depth_topics

    # add setpoint/desired topics if present
    for t in DEFAULT_SETPOINT_TOPICS + DEFAULT_DESIRED_TOPICS:
        if t in type_map:
            topics_to_read.append(t)

    # dedupe while preserving order
    seen = set()
    topics_to_read = [t for t in topics_to_read if not (t in seen or seen.add(t))]

    reader.set_filter(rosbag2_py.StorageFilter(topics=topics_to_read))

    imu_data = []
    depth_data = []
    setpoints = {t: [] for t in topics_to_read if t not in [IMU_TOPIC]}

    start_time = None

    TOPIC_MSG_MAP = {}
    # map known topics to message classes if available
    if Imu is not None:
        TOPIC_MSG_MAP[IMU_TOPIC] = Imu
    if Float32 is not None:
        for t in topics_to_read:
            if t != IMU_TOPIC:
                TOPIC_MSG_MAP[t] = Float32
    if Twist is not None:
        # if depth is published as Twist (unlikely) but include
        for t in depth_topics:
            TOPIC_MSG_MAP.setdefault(t, Twist)

    msg_count = 0
    while reader.has_next():
        topic, data, t_stamp = reader.read_next()
        msg_count += 1
        if start_time is None:
            start_time = t_stamp
        time_sec = (t_stamp - start_time) / 1e9

        msg_type = TOPIC_MSG_MAP.get(topic)
        # If we don't have a mapping, try to infer later by topic name
        if topic == IMU_TOPIC:
            try:
                msg = deserialize_message(data, Imu)
            except Exception:
                continue
            roll, pitch, yaw = quaternion_to_euler(
                msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w
            )
            imu_data.append({'Time': time_sec,
                             'Roll_deg': math.degrees(roll),
                             'Pitch_deg': math.degrees(pitch),
                             'Roll_rate_deg_s': math.degrees(msg.angular_velocity.x),
                             'Pitch_rate_deg_s': math.degrees(msg.angular_velocity.y)})

        else:
            # Try Float32 deserialization for setpoints/desired
            try:
                msg = deserialize_message(data, Float32)
                # treat as scalar setpoint
                setpoints.setdefault(topic, []).append({'Time': time_sec, 'Value': float(msg.data)})
                continue
            except Exception:
                pass

            # Try depth message with attribute 'depth'
            try:
                msg = deserialize_message(data, object)
            except Exception:
                # fallback: skip unknown message
                continue
            # try to access .depth attribute
            depth_val = None
            try:
                depth_val = float(msg.depth)
            except Exception:
                # maybe field name is 'data' or 'value'
                try:
                    depth_val = float(msg.data)
                except Exception:
                    depth_val = None
            if depth_val is not None:
                depth_data.append({'Time': time_sec, 'Depth_m': depth_val})

    # Build dataframes
    df_imu = pd.DataFrame(imu_data).sort_values(by='Time') if imu_data else pd.DataFrame()
    df_depth = pd.DataFrame(depth_data).sort_values(by='Time') if depth_data else pd.DataFrame()
    df_setpoints = {}
    for k, v in setpoints.items():
        if v:
            df_setpoints[k] = pd.DataFrame(v).sort_values(by='Time')

    print(f"Read {msg_count} messages. IMU samples: {len(df_imu)}, depth samples: {len(df_depth)}")
    return df_imu, df_depth, df_setpoints


def merge_and_plot(bag_path, df_imu, df_depth, df_setpoints, output_dir=None):
    if output_dir is None:
        if os.path.isdir(bag_path):
            bag_dir = os.path.abspath(bag_path)
        else:
            bag_dir = os.path.dirname(os.path.abspath(bag_path))
        output_dir = os.path.join(bag_dir, 'plots')

    os.makedirs(output_dir, exist_ok=True)

    # Pitch plot
    if not df_imu.empty:
        t = df_imu['Time'].values
        pitch = df_imu['Pitch_deg'].values
        pitch_rate = df_imu['Pitch_rate_deg_s'].values

        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True, constrained_layout=True)
        ax1.plot(t, pitch, label='Pitch (deg)', color='b')
        # overlay setpoints/desired if present
        for topic, dfsp in df_setpoints.items():
            if 'pitch' in topic or 'Pitch' in topic or 'set_pitch' in topic or 'desired_pitch' in topic:
                ax1.plot(dfsp['Time'].values, dfsp['Value'].values, label=f'{topic}', linestyle='--')
        ax1.set_ylabel('Pitch (deg)')
        ax1.grid(True)
        ax1.legend()

        ax2.plot(t, pitch_rate, label='Pitch rate (deg/s)', color='g')
        ax2.set_ylabel('Pitch rate (deg/s)')
        ax2.set_xlabel('Time (s)')
        ax2.grid(True)

        out_png = os.path.join(output_dir, 'pitch_plot.png')
        fig.suptitle('Pitch and Setpoints')
        fig.savefig(out_png, dpi=200)
        plt.close(fig)
        print(f'Saved: {out_png}')

        # Roll plot
        roll = df_imu['Roll_deg'].values
        roll_rate = df_imu['Roll_rate_deg_s'].values
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True, constrained_layout=True)
        ax1.plot(t, roll, label='Roll (deg)', color='b')
        for topic, dfsp in df_setpoints.items():
            if 'roll' in topic or 'Roll' in topic or 'set_roll' in topic or 'desired_roll' in topic:
                ax1.plot(dfsp['Time'].values, dfsp['Value'].values, label=f'{topic}', linestyle='--')
        ax1.set_ylabel('Roll (deg)')
        ax1.grid(True)
        ax1.legend()

        ax2.plot(t, roll_rate, label='Roll rate (deg/s)', color='g')
        ax2.set_ylabel('Roll rate (deg/s)')
        ax2.set_xlabel('Time (s)')
        ax2.grid(True)

        out_png = os.path.join(output_dir, 'roll_plot.png')
        fig.suptitle('Roll and Setpoints')
        fig.savefig(out_png, dpi=200)
        plt.close(fig)
        print(f'Saved: {out_png}')

    # Depth plot
    if not df_depth.empty:
        # align depth to imu timeline if possible
        if not df_imu.empty:
            base_df = df_imu[['Time']].copy()
            depth_aligned = pd.merge_asof(base_df, df_depth, on='Time', direction='nearest', tolerance=0.1)
            t = depth_aligned['Time'].values
            depth = depth_aligned['Depth_m'].values
        else:
            t = df_depth['Time'].values
            depth = df_depth['Depth_m'].values

        # compute depth rate (derivative)
        dt = np.diff(t)
        dz = np.diff(depth)
        depth_rate = np.concatenate([[0.0], dz / np.where(dt == 0, 1e-6, dt)])

        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8), sharex=True, constrained_layout=True)
        ax1.plot(t, depth, label='Depth (m)', color='m')
        # overlay setpoints
        for topic, dfsp in df_setpoints.items():
            if 'depth' in topic or 'Depth' in topic or 'set_depth' in topic or 'desired_depth' in topic:
                ax1.plot(dfsp['Time'].values, dfsp['Value'].values, label=f'{topic}', linestyle='--')
        ax1.invert_yaxis()
        ax1.set_ylabel('Depth (m)')
        ax1.grid(True)
        ax1.legend()

        ax2.plot(t, depth_rate, label='Depth rate (m/s)', color='c')
        ax2.set_ylabel('Depth rate (m/s)')
        ax2.set_xlabel('Time (s)')
        ax2.grid(True)

        out_png = os.path.join(output_dir, 'depth_plot.png')
        fig.suptitle('Depth and Setpoints')
        fig.savefig(out_png, dpi=200)
        plt.close(fig)
        print(f'Saved: {out_png}')


def main():
    parser = argparse.ArgumentParser(description='Plot IMU angles and setpoints from ROS2 bag')
    parser.add_argument('bag_path', type=str, help='Path to ROS2 bag directory')
    parser.add_argument('--output', type=str, default=None, help='Output plots directory (overrides bag/plots)')
    args = parser.parse_args()

    df_imu, df_depth, df_setpoints = read_bag(args.bag_path)
    if df_imu is None:
        print('Failed to read bag')
        return 1

    merge_and_plot(args.bag_path, df_imu, df_depth, df_setpoints, output_dir=args.output)
    return 0


if __name__ == '__main__':
    exit(main())
