import os
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from cv_bridge import CvBridge
import subprocess
import sys
import glob
from pathlib import Path

class ImageExtractor(Node):
    def __init__(self, bag_path, video_output_cam1='output_cam1.mp4', video_output_cam2='output_cam2.mp4', 
                 video_output_cam3='output_cam3.mp4', video_output_cam4='output_cam4.mp4', 
                 video_output_processed='output_processed.mp4', fps=30):
        super().__init__('image_extractor')
        self.bridge = CvBridge()
        self.fps = fps

        # Construct output file paths based on the bag file path
        bag_dir = os.path.dirname(bag_path)
        self.video_output_cam1 = os.path.join(bag_dir, video_output_cam1)
        self.video_output_cam2 = os.path.join(bag_dir, video_output_cam2)
        self.video_output_cam3 = os.path.join(bag_dir, video_output_cam3)
        self.video_output_cam4 = os.path.join(bag_dir, video_output_cam4)
        self.video_output_processed = os.path.join(bag_dir, video_output_processed)

        self.out_cam1 = None
        self.out_cam2 = None
        self.out_cam3 = None
        self.out_cam4 = None
        self.out_processed = None

        self.create_subscription(CompressedImage, '/cam1/camera/image_raw/compressed', self.image_callback_cam1, 10)
        self.create_subscription(CompressedImage, '/cam2/camera/image_raw/compressed', self.image_callback_cam2, 10)
        self.create_subscription(CompressedImage, '/cam3/camera/image_raw/compressed', self.image_callback_cam3, 10)
        self.create_subscription(CompressedImage, '/cam4/camera/image_raw/compressed', self.image_callback_cam4, 10)
        self.create_subscription(Image, '/processed_image_topic', self.image_callback_processed, 10)

    def image_callback_cam1(self, msg):
        cv_image = self.bridge.compressed_imgmsg_to_cv2(msg)
        if self.out_cam1 is None:
            height, width, _ = cv_image.shape
            self.out_cam1 = cv2.VideoWriter(self.video_output_cam1, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (width, height))
        self.out_cam1.write(cv_image)

    def image_callback_cam2(self, msg):
        cv_image = self.bridge.compressed_imgmsg_to_cv2(msg)
        if self.out_cam2 is None:
            height, width, _ = cv_image.shape
            self.out_cam2 = cv2.VideoWriter(self.video_output_cam2, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (width, height))
        self.out_cam2.write(cv_image)

    def image_callback_cam3(self, msg):
        cv_image = self.bridge.compressed_imgmsg_to_cv2(msg)
        if self.out_cam3 is None:
            height, width, _ = cv_image.shape
            self.out_cam3 = cv2.VideoWriter(self.video_output_cam3, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (width, height))
        self.out_cam3.write(cv_image)

    def image_callback_cam4(self, msg):
        cv_image = self.bridge.compressed_imgmsg_to_cv2(msg)
        if self.out_cam4 is None:
            height, width, _ = cv_image.shape
            self.out_cam4 = cv2.VideoWriter(self.video_output_cam4, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (width, height))
        self.out_cam4.write(cv_image)

    def image_callback_processed(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self.out_processed is None:
            height, width, _ = cv_image.shape
            self.out_processed = cv2.VideoWriter(self.video_output_processed, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (width, height))
        self.out_processed.write(cv_image)

    def close_writers(self):
        if self.out_cam1 is not None:
            self.out_cam1.release()
        if self.out_cam2 is not None:
            self.out_cam2.release()
        if self.out_cam3 is not None:
            self.out_cam3.release()
        if self.out_cam4 is not None:
            self.out_cam4.release()
        if self.out_processed is not None:
            self.out_processed.release()

def extract_frames_from_bag(bag_path):
    """Play a single bag file and extract frames to videos in the same directory.

    This initializes rclpy, creates a node, plays the bag, spins while the bag
    plays, then shuts down cleanly.
    """
    print(f"Processing bag: {bag_path}")
    rclpy.init()
    try:
        node = ImageExtractor(bag_path)

        # Play the bag using subprocess
        process = subprocess.Popen(['ros2', 'bag', 'play', bag_path])

        # Wait for the bag to finish playing
        while process.poll() is None:
            rclpy.spin_once(node)

        # Close video writers
        node.close_writers()
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass

def discover_bag_files(paths):
    """Given a list of paths (files, directories, or globs), yield bag file paths.

    We consider files ending with .db3 or .bag as bag files.
    """
    seen = set()
    for p in paths:
        # Expand user and vars
        p = os.path.expanduser(os.path.expandvars(p))

        # If it contains glob patterns, expand
        if any(ch in p for ch in ['*', '?', '[']):
            for match in glob.glob(p):
                for f in discover_bag_files([match]):
                    if f not in seen:
                        seen.add(f)
                        yield f
            continue

        path = Path(p)
        if path.is_file() and path.suffix in ['.db3', '.bag']:
            fp = str(path)
            if fp not in seen:
                seen.add(fp)
                yield fp
        elif path.is_dir():
            # Walk directory for bag files
            for root, _, files in os.walk(path):
                for name in files:
                    if name.endswith('.db3') or name.endswith('.bag'):
                        fp = os.path.join(root, name)
                        if fp not in seen:
                            seen.add(fp)
                            yield fp
        else:
            # Not a file or dir; warn and skip
            print(f"Warning: path not found or not a bag: {p}")


if __name__ == '__main__':
    if len(sys.argv) < 2:  # Check if at least one bag path was provided
        print("Usage: python3 extract_bag_videos.py /path/to/bag1.db3 [/path/to/bag_or_dir_or_glob ...]")
        sys.exit(1)

    input_paths = sys.argv[1:]
    bags = list(discover_bag_files(input_paths))
    if not bags:
        print("No bag files found for the provided paths.")
        sys.exit(2)

    for bag in bags:
        extract_frames_from_bag(bag)