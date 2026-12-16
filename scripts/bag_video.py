"""Writes the camera images of a bag into <bag>/video.mp4 at 30 fps.

usage: python3 bag_video.py <bag>   (with ROS sourced; record.sh runs it after recording)
"""
import subprocess
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage

bag = sys.argv[1]

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
reader.set_filter(rosbag2_py.StorageFilter(topics=["/flightgear/image/compressed"]))
ffmpeg = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "image2pipe", "-framerate", "30", "-i", "-",
                           "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", "-movflags", "+faststart",
                           f"{bag}/video.mp4"], stdin=subprocess.PIPE)
while reader.has_next():
    _, data, _ = reader.read_next()
    ffmpeg.stdin.write(bytes(deserialize_message(data, CompressedImage).data))
ffmpeg.stdin.close()
sys.exit(ffmpeg.wait())
