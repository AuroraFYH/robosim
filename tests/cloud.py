"""Check that the on-demand Gazebo point cloud agrees with the depth image."""
from pathlib import Path
import json
import time
import rclpy
import numpy as np
from sensor_msgs.msg import PointCloud2,Image

rclpy.init()
node=rclpy.create_node('depth_cloud_check')
clouds={}
depths={}


def stamp(m):
    return m.header.stamp.sec*10**9+m.header.stamp.nanosec


node.create_subscription(PointCloud2,'/sim/depth/points',lambda m:clouds.update({stamp(m):m}),3)
node.create_subscription(Image,'/camera/camera/depth/image_rect_raw',lambda m:depths.update({stamp(m):m}),3)
end=time.monotonic()+5
while time.monotonic()<end and not clouds.keys()&depths.keys():
    rclpy.spin_once(node,timeout_sec=.05)
    for d in (clouds,depths):
        if len(d)>6:
            d.pop(min(d))
key=next(iter(clouds.keys()&depths.keys()))
c=clouds[key]
d=depths[key]
offset=next(f.offset for f in c.fields if f.name=='z')
z=np.ndarray((c.height,c.width),dtype=np.float32,buffer=c.data,offset=offset,strides=(c.row_step,c.point_step))
depth=np.frombuffer(d.data,dtype=np.float32).reshape(d.height,d.width)
valid=np.isfinite(z)&np.isfinite(depth)
result={'frame':c.header.frame_id,'size':[c.width,c.height],'valid':int(valid.sum()),
        'z_mae_m':float(np.mean(np.abs(z[valid]-depth[valid])))}
print(result)
assert valid.sum()>10000 and result['z_mae_m']<.001
Path('docs/evidence/cloud.json').write_text(json.dumps(result,indent=2))
node.destroy_node()
rclpy.shutdown()
