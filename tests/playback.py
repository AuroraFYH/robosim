"""Compare bag metadata with actual live replay on a separate DDS domain."""
import os
import time
import json
import subprocess
import sys
from collections import Counter
from pathlib import Path
import yaml
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message

assert os.environ['ROS_DOMAIN_ID']=='43'
bag=Path(sys.argv[1])
metadata=yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
rclpy.init()
node=rclpy.create_node('replay_check')
expected={}
received=Counter()
static=QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL)
clock=[]


def receive(name, msg):
    received[name]+=1
    if name=='/clock':
        clock.append(msg.clock.sec+msg.clock.nanosec*1e-9)


for item in metadata['topics_with_message_count']:
    info=item['topic_metadata']
    name=info['name']
    expected[name]=item['message_count']
    node.create_subscription(get_message(info['type']),name,
        lambda msg,key=name:receive(key,msg),static if name=='/tf_static' else qos_profile_sensor_data if name=='/clock' else QoSProfile(depth=300 if name.endswith('imu') else 20))
assert not node.count_publishers('/clock')
with subprocess.Popen(['./tools/play.zsh',str(bag),'0.6'],stdin=subprocess.DEVNULL) as player:
    end=time.monotonic()+25
    while player.poll() is None and time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.05)
    if player.poll() is None:
        player.terminate()
    assert player.wait()==0
    for _ in range(100):
        rclpy.spin_once(node,timeout_sec=.003)
result={'expected':expected,'received':dict(received),'clock_samples':len(clock)}
print(result)
Path('docs/evidence/bag/replay.json').write_text(json.dumps(result,indent=2))
assert len(expected)==16 and min(expected.values())>0 and received==expected
assert all(x<y for x,y in zip(clock,clock[1:]))
node.destroy_node()
rclpy.shutdown()
