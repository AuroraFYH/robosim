"""Place the uncommanded rover at three known optical distances in basic."""
import subprocess
import json
import sys
from pathlib import Path

from gazebo_msgs.srv import SetEntityState, GetEntityState
from gazebo_msgs.msg import EntityState
import rclpy
from std_srvs.srv import Trigger

rclpy.init()
node=rclpy.create_node('range_test')


def call(srv,topic,**kw):
    client=node.create_client(srv,topic)
    assert client.wait_for_service(timeout_sec=5)
    fut=client.call_async(srv.Request(**kw))
    rclpy.spin_until_future_complete(node,fut,timeout_sec=6)
    assert fut.done() and fut.result().success
    node.destroy_client(client)


try:
    call(GetEntityState,'/gazebo/get_entity_state',name='range')
    for z in (1,2,4):
        s=EntityState(name='rover',reference_frame='world')
        s.pose.position.x=7.-z-.18
        s.pose.position.z=.142
        s.pose.orientation.w=1.
        call(SetEntityState,'/gazebo/set_entity_state',state=s)
        name=f'range{z}'
        subprocess.run([sys.executable,'tests/probe.py',name,'2'],check=True,stdout=subprocess.DEVNULL)
        m=json.loads((Path('docs/evidence')/name/'metrics.json').read_text())
        expected=19.180205/z
        print(z,expected,m.get('disparity_px'),m['depth'][-1],m['aligned_depth_to_color'][-1],
              list(m['frames']),flush=True)
        assert "disparity_px" in m, "No complete board detected in both views"
        assert abs(m['disparity_px'][0]-expected)<.5 and m['vertical_abs_px']<.5
        assert abs(m['depth'][-1]-z)<.02 and abs(m['aligned_depth_to_color'][-1]-z)<.02
finally:
    call(Trigger,'/rover/reset')
    node.destroy_node()
    rclpy.shutdown()
