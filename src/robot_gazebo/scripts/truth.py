#!/usr/bin/env python3
"""P3D reports world velocities. Rotate them into each child's local frame."""
import sys
import yaml
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from scipy.spatial.transform import Rotation


def xyz(v):
    return np.asarray([v.x,v.y,v.z])


def assign(v, a):
    v.x,v.y,v.z = a.tolist()


class Truth(Node):
    def __init__(self, config):
        super().__init__('truth_adapter')
        t = np.asarray(config['T_base_imu'])
        self.offset = t[:3,3]
        self.mount = Rotation.from_matrix(t[:3,:3])
        self.base = self.create_publisher(Odometry, '/ground_truth/odom', 20)
        self.imu = self.create_publisher(Odometry, '/ground_truth/imu_odom', 20)
        self.track = self.create_publisher(Path, '/ground_truth/path', 2)
        self.path = Path()
        self.previous = None
        self.create_subscription(Odometry, '/sim/truth', self.update, 50)

    def update(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        r = Rotation.from_quat([q.x,q.y,q.z,q.w])
        v,w = xyz(msg.twist.twist.linear), xyz(msg.twist.twist.angular)
        msg.child_frame_id = 'base_link'
        assign(msg.twist.twist.linear, r.inv().apply(v))
        assign(msg.twist.twist.angular, r.inv().apply(w))
        self.base.publish(msg)
        imu = Odometry(header=msg.header, child_frame_id='camera_imu_frame')
        arm = r.apply(self.offset)
        ri = r*self.mount
        assign(imu.pose.pose.position, xyz(pose.position)+arm)
        q = imu.pose.pose.orientation
        q.x,q.y,q.z,q.w = ri.as_quat().tolist()
        assign(imu.twist.twist.linear, ri.inv().apply(v+np.cross(w,arm)))
        assign(imu.twist.twist.angular, ri.inv().apply(w))
        self.imu.publish(imu)
        stamp = msg.header.stamp
        t = stamp.sec*10**9+stamp.nanosec
        if self.previous is not None:
            if t < self.previous or np.linalg.norm(xyz(pose.position)-xyz(self.path.poses[-1].pose.position)) > .5:
                self.path.poses.clear()
            elif t-self.previous < 200000000:
                return
        self.previous = t
        self.path.header = msg.header
        self.path.poses.append(PoseStamped(header=msg.header, pose=pose))
        if len(self.path.poses)>1000:
            self.path.poses.pop(0)
        self.track.publish(self.path)


if __name__ == '__main__':
    rclpy.init()
    with open(sys.argv[1]) as f:
        node = Truth(yaml.safe_load(f))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
