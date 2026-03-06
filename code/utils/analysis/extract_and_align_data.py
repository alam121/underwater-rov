import rosbag2_py
import argparse
import pandas as pd
import os
import numpy as np
import math
from rclpy.serialization import deserialize_message

# --- ROS Message Imports ---
# Import the message types you need.
# You MUST confirm the message type for your servo vector.
# Float64MultiArray is common. If it's different, change it here.
from sensor_msgs.msg import Imu, Joy
try:
    from atl_msgs.msg import ServosInput  # optional; old bags used atl_msgs
    HAS_ATL_MSGS = True
except Exception:
    ServosInput = None
    HAS_ATL_MSGS = False
# from atl_msgs.msg import Depth # Add this back if you need depth

# --- Topic Configuration ---
IMU_TOPIC = '/imu'
JOY_TOPIC = '/joy'
SERVO_TOPIC = '/servos_input' # The servo topic you mentioned

# Function to convert quaternion to Euler angles (in radians)
def quaternion_to_euler(x, y, z, w):
    """Convert quaternion (x, y, z, w) to Euler angles (roll, pitch, yaw)."""
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = +1.0 if t2 > +1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch = math.asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)

    return roll, pitch, yaw

def extract_and_align_data(bag_path):
    # Initialize rosbag2 reader
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions('', '')

    try:
        reader.open(storage_options, converter_options)
    except Exception as e:
        print(f"Error opening rosbag: {e}")
        return

    # Check which topics are available
    topic_types = reader.get_all_topics_and_types()
    type_map = {topic.name: topic.type for topic in topic_types}

    print("Available topics:")
    for name, mtype in type_map.items():
        print(f"  {name}: {mtype}")

    # --- Data Lists ---
    # We will store data from each topic in its own list of dictionaries
    imu_data = []
    joy_data = []
    servo_data = []

    start_time = None  # To store the starting time of the ROS bag

    # --- Message Type Mapping ---
    # This maps topics to the message type we need to deserialize
    # !! IMPORTANT !!
    # Change 'std_msgs/msg/Float64MultiArray' if your servo topic uses a different type!
    TOPIC_MSG_MAP = {
        IMU_TOPIC: Imu,
        JOY_TOPIC: Joy,
        # If ServosInput class is available use it; otherwise leave None and
        # attempt generic deserialization at runtime.
        SERVO_TOPIC: ServosInput if HAS_ATL_MSGS else None
    }

    # Filter topics to only read what we need
    topic_filter = [IMU_TOPIC, JOY_TOPIC, SERVO_TOPIC]
    reader.set_filter(rosbag2_py.StorageFilter(topics=topic_filter))

    print(f"\nReading data from: {', '.join(topic_filter)}...")

    while reader.has_next():
        topic, data, t_stamp = reader.read_next()

        if start_time is None:
            start_time = t_stamp  # Set the start time as the first timestamp

        time_sec = (t_stamp - start_time) / 1e9  # Convert to seconds from start

        # Deserialize the message based on its topic
        msg_type = TOPIC_MSG_MAP.get(topic)
        if not msg_type:
            print(f"Warning: No message type defined for topic {topic}")
            continue

        try:
            if msg_type is None:
                msg = deserialize_message(data, object)
            else:
                msg = deserialize_message(data, msg_type)
        except Exception as e:
            print(f"Warning: Failed to deserialize message from {topic}: {e}")
            continue

        # --- Process and Store IMU Data ---
        if topic == IMU_TOPIC:
            roll, pitch, yaw = quaternion_to_euler(
                msg.orientation.x, msg.orientation.y,
                msg.orientation.z, msg.orientation.w
            )
            imu_data.append({
                'Time': time_sec,
                'Roll': np.degrees(roll),
                'Pitch': np.degrees(pitch),
                'Yaw': np.degrees(yaw),
                'Roll_Rate': msg.angular_velocity.x,
                'Pitch_Rate': msg.angular_velocity.y,
                'Yaw_Rate': msg.angular_velocity.z,
                'Accel_X': msg.linear_acceleration.x,
                'Accel_Y': msg.linear_acceleration.y,
                'Accel_Z': msg.linear_acceleration.z
            })

        # --- Process and Store Joy Data ---
        elif topic == JOY_TOPIC:
            # Assuming your Joy mapping is:
            # Axes_0: Yaw
            # Axes_1: Pitch
            # Axes_2: Roll
            # ...
            # You might need to change these indices!
            joy_entry = {
                'Time': time_sec,
                'Joy_Roll': msg.axes[2] if len(msg.axes) > 2 else 0,
                'Joy_Pitch': msg.axes[1] if len(msg.axes) > 1 else 0,
                'Joy_Yaw': msg.axes[0] if len(msg.axes) > 0 else 0,
            }
            joy_data.append(joy_entry)

        # --- Process and Store Servo Data ---
        elif topic == SERVO_TOPIC:
            # Access servo inputs; msg may be a proper ServosInput or a generic
            # deserialized object when atl_msgs isn't importable. Be defensive.
            try:
                if hasattr(msg, 'inputs'):
                    servo_entry = {
                        'Time': time_sec,
                        'Servo_0_Cmd': msg.inputs[0].delta if len(msg.inputs) > 0 else 0,
                        'Servo_1_Cmd': msg.inputs[1].delta if len(msg.inputs) > 1 else 0,
                        'Servo_2_Cmd': msg.inputs[2].delta if len(msg.inputs) > 2 else 0,
                        'Servo_3_Cmd': msg.inputs[3].delta if len(msg.inputs) > 3 else 0,
                    }
                else:
                    # Try common field names for arrays
                    vals = []
                    try:
                        arr = getattr(msg, 'inputs', getattr(msg, 'data', []))
                        for i in range(4):
                            vals.append(arr[i].delta if hasattr(arr[i], 'delta') else (arr[i] if i < len(arr) else 0))
                    except Exception:
                        vals = [0, 0, 0, 0]
                    servo_entry = {
                        'Time': time_sec,
                        'Servo_0_Cmd': vals[0],
                        'Servo_1_Cmd': vals[1],
                        'Servo_2_Cmd': vals[2],
                        'Servo_3_Cmd': vals[3],
                    }
            except Exception:
                servo_entry = {
                    'Time': time_sec,
                    'Servo_0_Cmd': 0,
                    'Servo_1_Cmd': 0,
                    'Servo_2_Cmd': 0,
                    'Servo_3_Cmd': 0,
                }
            servo_data.append(servo_entry)

    # --- Data Alignment ---
    if not imu_data:
        print("No IMU data found. Cannot create aligned dataset.")
        return

    # Convert all data lists to Pandas DataFrames
    imu_df = pd.DataFrame(imu_data).sort_values(by='Time')

    # Use the IMU data as the "master" time index
    master_df = imu_df

    # Merge Joy data
    if joy_data:
        joy_df = pd.DataFrame(joy_data).sort_values(by='Time')
        master_df = pd.merge_asof(master_df, joy_df, on='Time',
                                  direction='nearest', tolerance=0.1)
    else:
        print("Warning: No Joy data found.")

    # Merge Servo data
    if servo_data:
        servo_df = pd.DataFrame(servo_data).sort_values(by='Time')
        master_df = pd.merge_asof(master_df, servo_df, on='Time',
                                  direction='nearest', tolerance=0.1)
    else:
        print("Warning: No Servo data found.")

    # --- Save the Final Dataset ---
    bag_directory = os.path.dirname(bag_path)
    output_csv_file = os.path.join(bag_directory, "aligned_rov_data.csv")
    master_df.to_csv(output_csv_file, index=False)

    print(f"\nSuccessfully extracted and aligned data!")
    print(f"Master dataset saved to: {output_csv_file}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Extract and align IMU, Joy, and Servo data from a ROS2 bag.")
    parser.add_argument("bag_path", type=str, help="Path to the ROS2 bag file.")
    args = parser.parse_args()
    extract_and_align_data(args.bag_path)