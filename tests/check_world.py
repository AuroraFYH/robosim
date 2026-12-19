"""Run against a fresh, unpaused T01 world with no other users."""
import time
import rclpy
from rosgraph_msgs.msg import Clock
from gazebo_msgs.srv import GetEntityState
from std_srvs.srv import Empty

rclpy.init()
node = rclpy.create_node('check_basic')
samples = []


def tick(msg):
    samples.append((time.monotonic(), msg.clock.sec + msg.clock.nanosec*1e-9))


def spin(seconds):
    until = time.monotonic()+seconds
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.05)


def call(endpoint, service=Empty, **args):
    client = node.create_client(service, endpoint)
    assert client.wait_for_service(timeout_sec=4), endpoint
    future = client.call_async(service.Request(**args))
    rclpy.spin_until_future_complete(node, future, timeout_sec=4)
    assert future.done(), endpoint
    return future.result()


node.create_subscription(Clock, '/clock', tick, rclpy.qos.qos_profile_sensor_data)
spin(3)
assert node.count_publishers('/clock') == 1 and len(samples)>5, len(samples)
assert all(b[1] > a[1] for a,b in zip(samples,samples[1:]))
wall, sim = (samples[-1][i]-samples[0][i] for i in (0,1))
print(f'clocks={len(samples)} wall={wall:.3f}s sim={sim:.3f}s RTF={sim/wall:.3f}')
assert call('/gazebo/get_entity_state', GetEntityState, name='range').success
try:
    call('/pause_physics')
    spin(.3)
    stamp = samples[-1][1]
    spin(.5)
    assert samples[-1][1] == stamp
finally:
    call('/unpause_physics')
spin(.5)
assert samples[-1][1] > stamp
print('range, pause, resume OK')
node.destroy_node()
rclpy.shutdown()
