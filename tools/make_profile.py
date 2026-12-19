"""Create an explicit experiment variant without editing the supplied defaults."""
import argparse
from pathlib import Path
import yaml

parser=argparse.ArgumentParser()
parser.add_argument('file', type=Path)
parser.add_argument('--disable',nargs='+',choices=['color','depth','stereo','imu'],default=[])
parser.add_argument('--camera-hz',type=int,choices=[10,15,20,30])
parser.add_argument('--imu-hz',type=int,choices=[50,100,200,250,500])
args=parser.parse_args()
c=yaml.safe_load((Path(__file__).resolve().parents[1]/'src/robot_gazebo/config/rig.yaml').read_text())
for key in args.disable:
    c[key]['enabled']=False
if args.camera_hz:
    for key in ('color','stereo','depth'):
        c[key]['hz']=args.camera_hz
if args.imu_hz:
    c['imu']['hz']=args.imu_hz
args.file.parent.mkdir(parents=True,exist_ok=True)
with args.file.open('x') as out:
    yaml.safe_dump(c,out,sort_keys=False)
print('Launch with config:='+str(args.file.resolve()))
