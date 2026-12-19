"""One coordinate convention for Gazebo, CameraInfo, TF and the calibration export."""
import math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import yaml


def matrix(pose):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler('xyz', pose[3:]).as_matrix()
    t[:3, 3] = pose[:3]
    return t


def pose(t):
    return ' '.join(map(str, [*t[:3, 3], *Rotation.from_matrix(t[:3, :3]).as_euler('xyz')]))


def generate(root, config, profile, output):
    c = yaml.safe_load(Path(config).read_text())
    m = matrix(c['mount'])
    b = c['baseline']
    assert 0 < b < 1
    optical = matrix([0, 0, 0, -math.pi/2, 0, -math.pi/2])
    imu = m @ matrix(c['imu']['pose'])
    c['T_base_imu'] = imu.tolist()
    c['profile'] = profile
    c['cameras'] = {}
    sensors = []
    mount = f'<visual name="rig"><pose>{pose(m @ matrix([-.025,0,0,0,0,0]))}</pose><geometry><box><size>0.04 0.14 0.035</size></box></geometry></visual>'
    # Lightweight mast from the deck to the rig, excluded from the optical path.
    top = (m @ matrix([-.025,0,0,0,0,0]))[:3,3]
    if top[2] > .07:
        mast_xyz = ' '.join(map(str, [top[0],top[1],(.07+top[2])/2]))
        mount += f"""<visual name="mast"><pose>{mast_xyz} 0 0 0</pose>
          <geometry><cylinder><radius>0.012</radius><length>{top[2]-.07}</length></cylinder></geometry>
          <material><diffuse>0.1 0.12 0.13 1</diffuse></material></visual>"""
    for kind, views in [('stereo', ['infra1', 'infra2']), ('color', ['color']), ('depth', ['depth'])]:
        p = c[kind]
        if not p['enabled']:
            continue
        width, height = p['width'], p['height']
        if min(width, height, p["hz"]) <= 0 or not 0 < p["hfov"] < math.pi:
            raise ValueError(f"Invalid dimensions, rate or horizontal FOV for {kind}")
        f = width / (2*math.tan(p['hfov']/2))
        cx, cy = (width-1)/2, (height-1)/2
        fmt = 'L8' if kind == 'stereo' else 'R8G8B8'
        typ = {'stereo':'multicamera','color':'camera','depth':'depth'}[kind]
        origin = m @ matrix(p.get('pose', [0]*6))
        near, far = p.get('near', .05), p.get('far', 60.)
        if not 0 < near < far:
            raise ValueError("Require 0 < near < far")
        xml = f"""<sensor type="{typ}" name="{kind}"><pose>{pose(origin)}</pose>
        <always_on>true</always_on><update_rate>{p['hz']}</update_rate>"""
        for i, name in enumerate(views):
            relative = matrix([0,-i*b,0,0,0,0])
            t = origin @ relative @ optical
            c['cameras'][name] = dict(
                frame='camera_'+name+'_optical_frame', width=width, height=height,
                K=[f,0.,cx,0.,f,cy,0.,0.,1.], D=[0.]*5, distortion_model='plumb_bob',
                P=[f,0.,cx,-i*f*b,0.,f,cy,0.,0.,0.,1.,0.],
                T_base_camera=t.tolist(), T_imu_camera=(np.linalg.inv(imu)@t).tolist())
            xml += f"""<camera name="{name}"><pose>{pose(relative)}</pose>
            <horizontal_fov>{p['hfov']}</horizontal_fov>
            <image><width>{width}</width><height>{height}</height><format>{fmt}</format></image>
            <clip><near>{near}</near><far>{far}</far></clip></camera>"""
        xml += f"""<plugin name="{kind}_bridge" filename="libgazebo_ros_camera.so">
          <ros><namespace>/sim</namespace></ros><camera_name>{kind}</camera_name>
          <frame_name>camera_{views[0]}_optical_frame</frame_name>
          <min_depth>{near}</min_depth><max_depth>{far}</max_depth></plugin></sensor>"""
        sensors.append(xml)
    if c['stereo']['enabled']:
        c['T_infra1_infra2'] = matrix([b,0,0,0,0,0]).tolist()
    plugins = []
    if c['imu']['enabled']:
        if not (0 < c['imu']['hz'] <= 1000 and 1000 % c['imu']['hz'] == 0):
            raise ValueError('IMU rate must divide the 1000 Hz physics rate')
        plugins.append(f"""<plugin name="imu_bridge" filename="libt01_imu.so">
          <rate>{c['imu']['hz']}</rate><mount>{pose(imu)}</mount></plugin>""")
    plugins.append(f"""<plugin name="truth" filename="libgazebo_ros_p3d.so">
          <ros><remapping>odom:=/sim/truth</remapping></ros>
          <frame_name>world</frame_name><body_name>base_link</body_name>
          <update_rate>{c['truth_hz']}</update_rate><gaussian_noise>0</gaussian_noise></plugin>""")
    sdf = (root/'models/rover.sdf').read_text().replace('</link>', mount+''.join(sensors)+'</link>',1)
    sdf = sdf.replace('</model>', ''.join(plugins)+'</model>')
    (output/'rover.sdf').write_text(sdf)
    (output/'calibration.yaml').write_text(yaml.safe_dump(c, sort_keys=False))
