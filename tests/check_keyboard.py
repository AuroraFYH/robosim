"""Drive using actual terminal keys in a pseudo-terminal, default spawn only."""
import os
import pty
import subprocess
import time

import rclpy
from gazebo_msgs.srv import GetEntityState

rclpy.init()
node = rclpy.create_node('key_test')
client = node.create_client(GetEntityState, '/gazebo/get_entity_state')
assert client.wait_for_service(timeout_sec=4)


def position():
    result = client.call_async(GetEntityState.Request(name='rover'))
    rclpy.spin_until_future_complete(node, result, timeout_sec=2)
    assert result.done() and result.result().success
    return result.result().state.pose.position.x


master, slave = pty.openpty()
with subprocess.Popen(['./keyboard.zsh'], stdin=slave, stdout=slave, stderr=slave) as keys:
    try:
        time.sleep(2)
        assert keys.poll() is None
        start = position()
        for _ in range(10):
            os.write(master, b'i')
            time.sleep(.1)
        os.write(master, b'k')
        time.sleep(.9)
        stop = position()
        time.sleep(.5)
        end = position()
        print('keyboard i / k:', start, stop, end)
        assert stop-start > .25 and abs(end-stop)<.01
    finally:
        os.write(master, b'\x03')
        keys.wait(timeout=5)
os.close(master)
os.close(slave)
node.destroy_node()
rclpy.shutdown()
