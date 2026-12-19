"""Sample headers, image geometry and IMU using a local ROS subscriber."""
import os
import sys
import time
import json
from collections import defaultdict
from pathlib import Path
from functools import partial

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image, Imu, CameraInfo
from nav_msgs.msg import Odometry, Path as NavPath
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rosgraph_msgs.msg import Clock

out = Path('docs/evidence') / sys.argv[1]
out.mkdir(parents=True, exist_ok=True)
seconds = float(sys.argv[2])
rclpy.init()
node = rclpy.create_node('probe')
stamps = defaultdict(list)
last = {}
imu = []
frames = {}
start = None


def cb(name, msg):
    global start
    if name=='tf':
        frames.update({t.child_frame_id:t.header.frame_id for t in msg.transforms})
        return
    t = msg.clock if name=='clock' else msg.header.stamp
    ns = t.sec*10**9+t.nanosec
    if start is None:
        return
    stamps[name].append(ns)
    last[name] = msg
    if name=='imu':
        a,g = msg.linear_acceleration, msg.angular_velocity
        imu.append([a.x,a.y,a.z,g.x,g.y,g.z])


base = '/camera/camera/'
for k in ('infra1','infra2','color','depth','aligned_depth_to_color'):
    topic = base+k+'/'
    suffix = 'image_raw' if k in ['color','aligned_depth_to_color'] else 'image_rect_raw'
    node.create_subscription(Image, topic+suffix, partial(cb,k), 10)
    node.create_subscription(CameraInfo, topic+'camera_info', partial(cb,k+'_info'), 20)
for k,typ,topic in [('clock',Clock,'/clock'),('imu',Imu,base+'imu'),('gt',Odometry,'/ground_truth/odom'),
                    ('gt_imu',Odometry,'/ground_truth/imu_odom'),('path',NavPath,'/ground_truth/path')]:
    node.create_subscription(typ, topic, partial(cb,k), QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT) if k=='clock' else 200 if k=='imu' else 30)
node.create_subscription(TFMessage, '/tf_static', partial(cb,'tf'),
                         QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
warm = time.monotonic()
while time.monotonic()-warm < 2:
    rclpy.spin_once(node,timeout_sec=.05)
start = time.monotonic()
while True:
    rclpy.spin_once(node,timeout_sec=.05)
    wall = time.monotonic()-start
    clk = stamps['clock']
    sim = (clk[-1]-clk[0])*1e-9 if clk else 0
    if min(sim,wall)>=seconds or wall > 3*seconds+5:
        break
report = dict(wall=wall,sim=sim,rtf=sim/wall,frames=frames,topics={})
for k,ts in stamps.items():
    if len(ts)<2:
        print('missing', k)
        continue
    d = np.diff(ts)*1e-9
    rate = 200 if k=='imu' else 5 if k=="path" else 100 if k in ('clock','gt','gt_imu') else 30
    report['topics'][k]=dict(n=len(ts),sim_hz=1/d.mean() if d.mean()>0 else None,wall_hz=len(ts)/wall,
        max_ms=d.max()*1000,min_ms=d.min()*1000,nonpositive=int(sum(d<=0)),
        gaps=int(np.maximum(0,np.rint(d*rate)-1).sum()))
    if k.endswith('_info'):
        report['topics'][k]['unmatched']=len(set(ts)^set(stamps[k[:-5]]))
for a,b in [('infra1','infra2'),('color','depth')]:
    pair = a+'_'+b
    report[pair] = dict(common=len(set(stamps[a])&set(stamps[b])),
                        unmatched=len(set(stamps[a])^set(stamps[b])))
if imu:
    report['imu_mean']=np.mean(imu,axis=0).tolist()
    report['imu_std']=np.std(imu,axis=0).tolist()
    report['orientation_flag']=last['imu'].orientation_covariance[0]
corners = {}
for k,m in last.items():
    if not isinstance(m, Image):
        continue
    depth = 'depth' in k
    typ = np.float32 if m.encoding=='32FC1' else np.uint16 if depth else np.uint8
    img = np.frombuffer(m.data,typ).reshape(m.height,m.width,-1).squeeze()
    centre=img[m.height//2-20:m.height//2+20,m.width//2-20:m.width//2+20]
    valid=centre[np.isfinite(centre)]
    report[k]=[m.encoding,m.header.frame_id,m.width,m.height,float(np.median(valid)) if valid.size else None]
    if depth:
        img = np.nan_to_num(img.astype(float)*(1000 if typ==np.float32 else 1)).clip(0,65535).astype('uint16')
    elif m.encoding=='rgb8':
        img = cv2.cvtColor(img,cv2.COLOR_RGB2BGR)
    cv2.imwrite(str(out/(k+'.png')),img)
    if k.startswith('infra'):
        found, pts = cv2.findChessboardCornersSB(img,(11,7), flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        if found:
            corners[k] = pts.reshape(-1,2)
if len(corners)==2:
    diff=corners['infra1']-corners['infra2']
    report['disparity_px']=np.median(diff,axis=0).tolist()
    report['vertical_abs_px']=float(np.median(abs(diff[:,1])))
if 'gt' in last:
    p=last['gt'].pose.pose.position
    report['gt_xyz']=[p.x,p.y,p.z]
report['graph'] = dict(node.get_topic_names_and_types())
(out/'metrics.json').write_text(json.dumps(report,indent=2))
np.savez_compressed(out/'timestamps.npz',**stamps)
del report['graph']
print({k:v for k,v in report.items() if k!='topics'})
for k,v in report['topics'].items():
    print(k,v['n'],round(v["sim_hz"] or 0,2),v['gaps'],v.get('unmatched',''))
node.destroy_node()
rclpy.shutdown()
