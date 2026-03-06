#!/usr/bin/env python3
"""
Quick utility to inspect topics in a ROS2 bag file.
Shows all available topics and their message types.

Usage:
    python3 inspect_bag_topics.py ~/ROSBAGS/rosbag_20241102_143000
"""

import rosbag2_py
import argparse
import sys


def inspect_bag(bag_path):
    """Print all topics and their message types from a ROS2 bag."""
    print(f"\nInspecting bag: {bag_path}")
    print("=" * 80)

    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions('', '')

    try:
        reader.open(storage_options, converter_options)
    except Exception as e:
        print(f"Error opening rosbag: {e}")
        return False

    # Get all topics and types
    topic_types = reader.get_all_topics_and_types()

    if not topic_types:
        print("No topics found in bag!")
        return False

    print(f"\nFound {len(topic_types)} topics:\n")

    # Sort by topic name for easier reading
    sorted_topics = sorted(topic_types, key=lambda x: x.name)

    # Find max topic name length for alignment
    max_name_len = max(len(t.name) for t in sorted_topics)

    print(f"{'Topic Name':<{max_name_len}}  Message Type")
    print("-" * 80)

    for topic_info in sorted_topics:
        print(f"{topic_info.name:<{max_name_len}}  {topic_info.type}")

    print("\n" + "=" * 80)

    # Get metadata
    metadata = reader.get_metadata()
    print(f"\nBag Metadata:")
    print(f"  Message count: {metadata.message_count}")
    print(f"  Duration: {metadata.duration.nanoseconds / 1e9:.2f} seconds")
    print(f"  Start time: {metadata.starting_time.nanoseconds / 1e9:.2f}")
    print(f"  Storage: {metadata.storage_identifier}")
    print()

    return True


def main():
    parser = argparse.ArgumentParser(
        description="Inspect topics in a ROS2 bag file",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
    python3 inspect_bag_topics.py ~/ROSBAGS/rosbag_20241102_143000
    python3 inspect_bag_topics.py /path/to/rosbag
        """
    )
    parser.add_argument('bag_path', type=str, help='Path to ROS2 bag directory')

    args = parser.parse_args()

    success = inspect_bag(args.bag_path)
    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
