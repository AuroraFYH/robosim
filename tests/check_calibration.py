"""Offline audit of live camera metadata and TF from a known bag."""
import sys
from pathlib import Path
import json
import sqlite3
import yaml
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def transform(p, q):
    t=np.eye(4)
    t[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
    t[:3,3]=[p.x,p.y,p.z]
    return t


def stamp(m):
    return m.header.stamp.sec*10**9+m.header.stamp.nanosec


folder=Path(sys.argv[1])
c=yaml.safe_load((folder/'calibration.yaml').read_text())
db=sqlite3.connect(f'file:{next(folder.glob("*.db3"))}?mode=ro',uri=True)
topics={name:(idx,get_message(typ)) for idx,name,typ in db.execute('SELECT id,name,type FROM topics')}
assert '/odom' not in topics


def stream(topic):
    idx,cls=topics[topic]
    for data, in db.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY id',(idx,)):
        yield deserialize_message(data,cls)


frames={}
for m in stream('/tf_static'):
    for tf in m.transforms:
        if tf.child_frame_id == "t01_view_origin" and tf.header.frame_id == "world":
            continue
        assert tf.header.frame_id=='base_link'
        frames[tf.child_frame_id]=transform(tf.transform.translation,tf.transform.rotation)
np.testing.assert_allclose(c['T_base_imu'],frames['camera_imu_frame'],atol=1e-10)
report={}
for key in [*c['cameras'],'aligned_depth_to_color']:
    cam=c['cameras']['color' if key.startswith('aligned') else key]
    trans=frames[cam['frame']]
    np.testing.assert_allclose(cam['T_base_camera'],trans,atol=1e-10)
    np.testing.assert_allclose(np.array(c['T_base_imu']) @ cam['T_imu_camera'],trans,atol=1e-10)
    prefix='/camera/camera/'+key+'/'
    info=list(stream(prefix+'camera_info'))
    for m in info:
        assert m.header.frame_id==cam['frame']
        np.testing.assert_allclose(m.k,cam['K'])
        np.testing.assert_allclose(m.p,cam['P'])
        assert np.all(np.asarray(m.d)==0)
    stamps=[]
    suffix='image_raw' if key in ['color','aligned_depth_to_color'] else 'image_rect_raw'
    for m in stream(prefix+suffix):
        assert m.header.frame_id==cam['frame']
        assert (m.width,m.height)==(cam['width'],cam['height'])
        stamps.append(stamp(m))
    report[key]=[len(info),len(stamps),len(set(stamps)^set(map(stamp,info)))]
right=c['cameras']['infra2']
assert abs(right['P'][3]/right['K'][0]+c['baseline'])<1e-9
np.testing.assert_allclose(np.linalg.inv(frames['camera_infra1_optical_frame'])@
                           frames['camera_infra2_optical_frame'],c['T_infra1_infra2'],atol=1e-10)
poses={}
for name in ('odom','imu_odom'):
    poses[name]={stamp(m):transform(m.pose.pose.position,m.pose.pose.orientation)
                 for m in stream('/ground_truth/'+name)}
keys=poses['odom'].keys() & poses['imu_odom'].keys()
error=max(float(np.abs(poses['odom'][k]@c['T_base_imu']-poses['imu_odom'][k]).max()) for k in keys)
assert error < 1e-9
report['base_imu']={'pairs':len(keys),'max_abs':error}
print(report)
Path('docs/evidence/bag/calibration_check.json').write_text(json.dumps(report,indent=2))
