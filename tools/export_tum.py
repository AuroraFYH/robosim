#!/usr/bin/env python3
"""Stream both ground truth poses into TUM text files, no rosbag required."""
from pathlib import Path
import argparse
import rclpy
from nav_msgs.msg import Odometry


def write(file, m):
    s, p, q = m.header.stamp, m.pose.pose.position, m.pose.pose.orientation
    file.write(f'{s.sec}.{s.nanosec:09d} {p.x} {p.y} {p.z} {q.x} {q.y} {q.z} {q.w}\n')


parser = argparse.ArgumentParser()
parser.add_argument('output', type=Path, help='New directory')
args = parser.parse_args()
args.output.mkdir(parents=True, exist_ok=False)
rclpy.init()
node = rclpy.create_node('export_tum')
with (args.output/'base.tum').open('x') as base, (args.output/'imu.tum').open('x') as imu:
    node.create_subscription(Odometry,'/ground_truth/odom',lambda msg:write(base,msg),200)
    node.create_subscription(Odometry,'/ground_truth/imu_odom',lambda msg:write(imu,msg),200)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
