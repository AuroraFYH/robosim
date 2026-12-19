#!/usr/bin/env python3
import ctypes
from pathlib import Path
from ament_index_python.packages import get_package_prefix
from functools import partial
import sys
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
from scipy.spatial.transform import Rotation

PREFIX = '/camera/camera/'


def shift(header, seconds):
    if seconds:
        ns = Time.from_msg(header.stamp).nanoseconds + round(seconds*1e9)
        header.stamp = Time(nanoseconds=max(0, ns)).to_msg()


class Rig(Node):
    def __init__(self, c):
        super().__init__('sensor_adapter')
        self.c = c
        self.channels = {}
        transforms = []
        for name, cam in c['cameras'].items():
            kind = 'stereo' if name.startswith('infra') else name
            source = {'stereo': 'stereo/'+name, 'color': 'color', 'depth': 'depth/depth'}[kind]
            self.channel(name, cam, 'image_raw' if name=='color' else 'image_rect_raw')
            self.create_subscription(Image, '/sim/'+source+'/image_raw',
                                     partial(self.image, name, kind), 5)
            transforms.append((cam['frame'], cam['T_base_camera']))
        transforms.append(('camera_imu_frame', c['T_base_imu']))
        self.tf = StaticTransformBroadcaster(self)
        messages = []
        for frame, t in transforms:
            tr = TransformStamped()
            tr.header.frame_id = 'base_link'
            tr.child_frame_id = frame
            t = np.array(t)
            v, q = tr.transform.translation, tr.transform.rotation
            v.x, v.y, v.z = t[:3,3].tolist()
            q.x,q.y,q.z,q.w = Rotation.from_matrix(t[:3,:3]).as_quat().tolist()
            messages.append(tr)
        self.tf.sendTransform(messages)
        self.align = None
        if 'color' in c['cameras'] and 'depth' in c['cameras']:
            color, depth = c['cameras']['color'], c['cameras']['depth']
            self.channel('aligned_depth_to_color', color, 'image_raw')
            lib = Path(get_package_prefix('robot_gazebo'))/'lib/libt01_align.so'
            self.align = ctypes.CDLL(str(lib)).register_depth
            f32 = np.ctypeslib.ndpointer(np.float32, flags='C_CONTIGUOUS')
            f64 = np.ctypeslib.ndpointer(np.float64, flags='C_CONTIGUOUS')
            self.align.argtypes = [f32, ctypes.c_int, ctypes.c_int]*2 + [f64]*3
            self.align.restype = None
            self.kd = np.array(depth['K'])
            self.kc = np.array(color['K'])
            self.extr = np.linalg.inv(color['T_base_camera']) @ depth['T_base_camera']
            self.buffer = np.empty((color['height'],color['width']), np.float32)
        if c['imu']['enabled']:
            p = c['imu']
            self.noise = p[c['profile']]
            self.rng = np.random.default_rng(p['seed'])
            self.walk = np.zeros((2,3))
            self.last = None
            self.imu_pub = self.create_publisher(Imu, PREFIX+'imu', 100)
            self.create_subscription(Imu, '/sim/imu', self.imu, 100)

    def channel(self, name, cam, suffix):
        info = CameraInfo(width=cam['width'], height=cam['height'], distortion_model='plumb_bob',
                          k=cam['K'], d=cam['D'], r=np.eye(3).flatten().tolist(), p=cam['P'])
        topic = PREFIX+name+'/'
        self.channels[name] = (self.create_publisher(Image, topic+suffix, 5),
                               self.create_publisher(CameraInfo, topic+'camera_info', 5), info, cam['frame'])

    def send(self, name, msg):
        image, metadata, info, frame = self.channels[name]
        msg.header.frame_id = frame
        info.header = msg.header
        image.publish(msg)
        metadata.publish(info)

    def image(self, name, kind, msg):
        shift(msg.header, self.c[kind]['offset_s'])
        self.send(name, msg)
        if kind == 'depth' and self.align:
            if msg.encoding != '32FC1' or msg.step != msg.width*4 or msg.is_bigendian:
                raise ValueError('Expected native float depth')
            expected = self.c["cameras"]["depth"]
            if (msg.width,msg.height) != (expected["width"],expected["height"]):
                raise ValueError("Depth dimensions differ from calibration")
            z = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
            h, w = self.buffer.shape
            self.align(z, msg.width, msg.height, self.buffer, w, h, self.kd, self.kc, self.extr)
            aligned = Image(width=w,height=h,step=4*w,encoding='32FC1')
            aligned.header.stamp = msg.header.stamp
            aligned.data.frombytes(self.buffer.tobytes())
            self.send('aligned_depth_to_color', aligned)

    def imu(self, msg):
        msg.orientation.x = msg.orientation.y = msg.orientation.z = 0.
        msg.orientation.w = 1.
        msg.orientation_covariance = [-1.] + [0.]*8
        shift(msg.header, self.c['imu']['offset_s'])
        t = Time.from_msg(msg.header.stamp).nanoseconds
        dt = 0 if self.last is None else max(0, (t-self.last)*1e-9)
        self.last = t
        if self.c['profile'] == 'noisy':
            for i,v in enumerate((msg.linear_acceleration, msg.angular_velocity)):
                self.walk[i] += self.rng.normal(size=3)*self.noise['walk'][i]*dt**.5
                std = self.noise['white'][i]
                dv = self.walk[i] + self.noise['bias'][i] + self.rng.normal(size=3)*std
                v.x, v.y, v.z = (np.array([v.x,v.y,v.z])+dv).tolist()
                cov = (np.eye(3)*std**2).flatten().tolist()
                if i:
                    msg.angular_velocity_covariance = cov
                else:
                    msg.linear_acceleration_covariance = cov
        self.imu_pub.publish(msg)


if __name__ == '__main__':
    rclpy.init()
    with open(sys.argv[1]) as f:
        node = Rig(yaml.safe_load(f))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
