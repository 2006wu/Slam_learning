#!/usr/bin/env python3
"""Replay a deterministic stationary LiDAR bag through the ROS adapter."""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import serialize_message
from rclpy.time import Time
from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions, TopicMetadata
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


def write_bag(path):
    writer = SequentialWriter()
    writer.open(StorageOptions(uri=str(path), storage_id="mcap"), ConverterOptions("", ""))
    writer.create_topic(TopicMetadata(
        id=0, name="/tf", type="tf2_msgs/msg/TFMessage", serialization_format="cdr"))
    writer.create_topic(TopicMetadata(
        id=1, name="/scan", type="sensor_msgs/msg/LaserScan", serialization_format="cdr"))
    for index in range(24):
        nanoseconds = 10_000_000_000 + index * 100_000_000
        stamp = Time(nanoseconds=nanoseconds).to_msg()
        transform = TransformStamped()
        transform.header.frame_id = "odom"
        transform.header.stamp = stamp
        transform.child_frame_id = "laser"
        transform.transform.rotation.w = 1.0
        writer.write("/tf", serialize_message(TFMessage(transforms=[transform])), nanoseconds)
        scan = LaserScan()
        scan.header.frame_id = "laser"
        scan.header.stamp = stamp
        scan.angle_min = -math.pi / 2.0
        scan.angle_increment = math.pi / 59.0
        scan.angle_max = math.pi / 2.0
        scan.range_min = 0.1
        scan.range_max = 8.0
        scan.ranges = [2.0 + 0.2 * math.sin(index * 0.4) for index in range(60)]
        writer.write("/scan", serialize_message(scan), nanoseconds + 25_000_000)
    writer.close()


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def check(path):
    rclpy.init()
    node = rclpy.create_node("slam_replay_check")
    poses = []
    occupied = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(PoseStamped, "/my_slam/pose", poses.append, 10)
    node.create_subscription(
        OccupancyGrid, "/my_slam/map",
        lambda message: occupied.append(any(value >= 50 for value in message.data)), qos)

    executable = Path(get_package_prefix("my_slam")) / "lib/my_slam/slam_node"
    with (path.parent / "slam.log").open("w+") as log:
        slam = subprocess.Popen(
            [str(executable), "--ros-args", "-p", "use_sim_time:=true",
             "-p", "map_publish_period_sec:=0.2"],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            with (path.parent / "player.log").open("w+") as player_log:
                player = subprocess.Popen(
                    ["ros2", "bag", "play", str(path), "--delay", "2", "--clock", "50"],
                    stdout=player_log, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    deadline = time.monotonic() + 15
                    while time.monotonic() < deadline:
                        rclpy.spin_once(node, timeout_sec=0.1)
                        if player.poll() not in (None, 0) or slam.poll() is not None:
                            break
                        if len(poses) >= 16 and any(occupied) and player.poll() == 0:
                            break
                    if player.poll() != 0 or slam.poll() is not None or len(poses) < 16 or not any(occupied):
                        player_log.seek(0)
                        raise RuntimeError(f"Replay yielded {len(poses)} poses; player log:\n{player_log.read()}")
                    if any(p.header.frame_id != "map" or not math.isfinite(p.pose.position.x)
                           or not math.isfinite(p.pose.position.y)
                           or math.hypot(p.pose.position.x, p.pose.position.y) > 0.05 for p in poses):
                        raise RuntimeError("Stationary replay drift exceeded 0.05 m or produced an invalid pose.")
                    print(f"PASS: {len(poses)} map-frame poses, occupied map cells, and drift within 0.05 m.")
                finally:
                    stop(player)
        except Exception:
            log.seek(0)
            print(log.read())
            raise
        finally:
            stop(slam)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="my-slam-replay-") as folder:
        bag = Path(folder) / "stationary"
        write_bag(bag)
        check(bag)
