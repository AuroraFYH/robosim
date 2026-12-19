"""Closed course fixture only. Ground truth is used by this test, never by an estimator."""
import json
from pathlib import Path
import time
from math import atan2, cos, sin, hypot
import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, Imu

cv2.setNumThreads(1)
folder = Path('docs/evidence/loop')
folder.mkdir(exist_ok=True, parents=True)
rclpy.init()
n = rclpy.create_node('park_test')
pub = n.create_publisher(Twist, '/cmd_vel', 1)
poses, gyro, tracks, snapshots = [], [], [], []
images = []


def ts(m):
    s = m.header.stamp
    return s.sec + s.nanosec*1e-9


def odom(m):
    p,q=m.pose.pose.position,m.pose.pose.orientation
    poses.append([ts(m),p.x,p.y,2*atan2(q.z,q.w),m.twist.twist.angular.z])


def optical(m):
    if not poses:
        return
    im=np.frombuffer(m.data,np.uint8).reshape(m.height,m.width)
    images.append((ts(m),im))
    if len(images)<16:
        return
    # Independent 16-frame bursts; reject outliers by a forward/backward check.
    start, prev=images[0]
    pts=cv2.goodFeaturesToTrack(prev,300,.012,8)
    if pts is not None:
        count=len(pts)
        cells=len(set(map(tuple, (pts[:,0,:]/[m.width/8,m.height/6]).astype(int))))
        survivors=[]
        for j,(_,cur) in enumerate(images[1:],1):
            if len(pts):
                nxt,ok,_=cv2.calcOpticalFlowPyrLK(prev,cur,pts,None)
                back,valid,_=cv2.calcOpticalFlowPyrLK(cur,prev,nxt,None)
                mask=(ok[:,0]>0)&(valid[:,0]>0)&(np.linalg.norm((back-pts)[:,0],axis=1)<1.)
                pts=nxt[mask]
            if j in (5,15):
                survivors.append(len(pts)/count)
            prev=cur
        tracks.append([start,ts(m)-start,count,cells,*survivors])
    images.clear()


def photo(m):
    if len(snapshots)<=leg:
        img=np.frombuffer(m.data,np.uint8).reshape(m.height,m.width,3)
        cv2.imwrite(str(folder/f'segment{leg}.jpg'),img[:,:,::-1])
        snapshots.append(ts(m))


n.create_subscription(Odometry,'/ground_truth/odom',odom,100)
n.create_subscription(Imu,'/camera/camera/imu',lambda m:gyro.append([ts(m),m.angular_velocity.z]),200)
n.create_subscription(Image,'/camera/camera/infra1/image_rect_raw',optical,30)
n.create_subscription(Image,'/camera/camera/color/image_raw',photo,3)


def send(v,w):
    m=Twist()
    m.linear.x=float(v)
    m.angular.z=float(w)
    pub.publish(m)


leg=0
targets=[(9,0),(9,12),(-9,12),(-9,0),(-6,0)]
deadline=time.monotonic()+220
next_send=0
try:
    while leg<len(targets):
        rclpy.spin_once(n,timeout_sec=.02)
        if time.monotonic()>deadline:
            raise TimeoutError(leg)
        if not poses or poses[-1][0]<next_send:
            continue
        t,x,y,yaw,_=poses[-1]
        next_send=t+.05
        if leg==0 and len(poses)<40:
            assert hypot(x+6,y)<.25,'Start a fresh park at the default position'
            continue
        dx,dy=targets[leg][0]-x,targets[leg][1]-y
        dist=hypot(dx,dy)
        if dist<.12:
            send(0,0)
            print('corner',leg,x,y,flush=True)
            leg+=1
            continue
        angle=atan2(dy,dx)-yaw
        err=atan2(sin(angle),cos(angle))
        send(min(.68,dist*.9) if abs(err)<.25 else 0,np.clip(1.55*err,-.85,.85))
finally:
    send(0,0)
    np.savetxt(folder/'route.csv',poses,delimiter=',',header='time,x,y,yaw,angular_z')
    np.savetxt(folder/'features.csv',tracks,delimiter=',',header='time,dt,corners,cells,klt5,klt15')
    np.savetxt(folder/'gyro.csv',gyro,delimiter=',')
    n.destroy_node()
    rclpy.shutdown()
p=np.array(poses)
g=np.array(gyro)
a=np.array(tracks)
a=a[(a[:,1]>.49)&(a[:,1]<.51)]
valid=np.abs(g[:,1])>.3
delta=g[valid,1]-np.interp(g[valid,0],p[:,0],p[:,4])
result=dict(length=np.linalg.norm(np.diff(p[:,1:3],axis=0),axis=1).sum(),
            elapsed=p[-1,0]-p[0,0],finish_error=hypot(p[-1,1]+6,p[-1,2]),
            valid_windows=len(a),median=a[:,2:].mean(0).tolist(),p10=np.percentile(a[:,2:],10,axis=0).tolist(),
            gyro_abs_median=np.median(abs(delta)),max_gyro=g[:,1].max())
result['median']=np.median(a[:,2:],axis=0).tolist()
(folder/'summary.json').write_text(json.dumps(result,indent=2))
print(result)
