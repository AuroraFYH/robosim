"""Integration test for the default pose, basic world and default limits."""
import math
import time
import rclpy
from gazebo_msgs.srv import GetEntityState, SetEntityState
from gazebo_msgs.msg import EntityState
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger

rclpy.init()
node = rclpy.create_node('drive_test')
pub = node.create_publisher(Twist, '/cmd_vel', 1)
limited = []
node.create_subscription(Twist, '/rover/limited_cmd_vel',
                         lambda t: limited.append((t.linear.x, t.angular.z)), 100)


def call(endpoint, srv, **args):
    client = node.create_client(srv, endpoint)
    assert client.wait_for_service(timeout_sec=4), endpoint
    f = client.call_async(srv.Request(**args))
    rclpy.spin_until_future_complete(node, f, timeout_sec=4)
    assert f.done() and f.result().success, endpoint
    node.destroy_client(client)
    return f.result()


def drive(seconds, v=None, w=0.):
    deadline = time.monotonic()+seconds
    next_send = 0.
    while time.monotonic() < deadline:
        if v is not None and time.monotonic() >= next_send:
            t = Twist()
            t.linear.x, t.angular.z = float(v), float(w)
            pub.publish(t)
            next_send = time.monotonic()+.05
        rclpy.spin_once(node, timeout_sec=.01)


def state(label):
    s = call('/gazebo/get_entity_state', GetEntityState, name='rover').state
    p, q = s.pose.position, s.pose.orientation
    yaw = 2*math.atan2(q.z, q.w)
    print(f'{label}: x={p.x:.4f} y={p.y:.4f} yaw={yaw:.4f} vx={s.twist.linear.x:.4f}', flush=True)
    return p.x, p.y, yaw, s.twist.linear.x


def reset():
    call('/rover/reset', Trigger)
    drive(.6)
    x, y, yaw, v = state('reset')
    assert abs(x+6)<.03 and abs(y)<.01 and abs(yaw)<.02 and abs(v)<.01


try:
    drive(.6)
    reset()
    drive(1.6, 3)
    x, y, _, v = state('forward')
    assert x > -5.5 and abs(y)<.03 and .7 < v < .85
    drive(2)
    stopped, _, _, v = state('timeout')
    assert abs(v)<.01
    drive(1.4, -.5)
    assert state('reverse')[0] < stopped-.3
    reset()
    drive(1.3, 0, 5)
    x, y, yaw, _ = state('rotate')
    assert abs(x+6)<.03 and abs(y)<.03 and yaw>.7
    reset()
    drive(1.5, .45, -.6)
    x, y, yaw, _ = state('turn')
    assert x>-5.8 and y<-.04 and yaw<-.4
    reset()
    s = EntityState(name='rover', reference_frame='world')
    s.pose.position.x, s.pose.position.z = 6.1, .142
    s.pose.orientation.w = 1.
    call('/gazebo/set_entity_state', SetEntityState, state=s)
    drive(2.2, .6)
    assert 6.74 < state('collision')[0] < 6.76
    assert not any(node.count_publishers(t) for t in ['/odom','/tf'])
    for i, cap in enumerate((.8, 1.5)):
        peak = max(abs(t[i]) for t in limited)
        print('peak', i, peak)
        assert abs(peak-cap)<.001
    print('motion, collision, limits, TF isolation OK')
finally:
    drive(.15, 0)
    reset()
    node.destroy_node()
    rclpy.shutdown()
