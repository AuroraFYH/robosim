#!/usr/bin/env python3
"""Rate limit Twist in simulation time and coordinate resets."""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.task import Future
from rclpy.clock import Clock, ClockType
from std_srvs.srv import Empty, Trigger


def clamp(value, limit):
    return max(-limit, min(value, limit))


class Guard(Node):
    def __init__(self):
        super().__init__('drive_guard')
        def positive(name):
            v = self.declare_parameter(name, 0.0).value
            if not math.isfinite(v) or v <= 0:
                raise ValueError(name)
            return v

        self.limits = positive('max_speed'), positive('max_yaw_rate')
        self.rates = positive('acceleration'), positive('yaw_acceleration')
        self.timeout = positive('timeout')
        self.output = self.create_publisher(Twist, '/rover/limited_cmd_vel', 1)
        self.create_subscription(Twist, '/cmd_vel', self.command, 1)
        self.reset_client = self.create_client(Empty, '/reset_world')
        self.create_service(Trigger, '/rover/reset', self.reset,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.resetting = False
        self.clear()
        self.create_timer(.02, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def clear(self):
        self.target = self.current = (0., 0.)
        self.last = self.received = self.now()
        self.output.publish(Twist())

    def command(self, msg):
        if self.resetting:
            return
        self.received = self.now()
        values = msg.linear.x, msg.angular.z
        self.target = tuple(clamp(v, m) for v, m in zip(values, self.limits)) \
            if all(map(math.isfinite, values)) else (0., 0.)

    def step(self):
        now = self.now()
        if self.resetting or now < self.last:
            self.clear()
            return
        dt = min(.05, now - self.last)
        self.last = now
        if now - self.received > self.timeout:
            self.target = (0., 0.)
        self.current = tuple(v + clamp(t-v, a*dt)
                             for v, t, a in zip(self.current, self.target, self.rates))
        out = Twist()
        out.linear.x, out.angular.z = self.current
        self.output.publish(out)

    async def reset(self, request, response):
        if not self.reset_client.service_is_ready():
            response.message = 'Gazebo reset_world unavailable'
            return response
        self.resetting = True
        try:
            self.clear()
            # Let the wheel joints brake before teleporting the chassis.
            # A steady timer also lets reset finish while physics is paused.
            stopped = Future()
            def brake_done():
                if not stopped.done():
                    stopped.set_result(True)
            timer = self.create_timer(.85, brake_done, clock=Clock(clock_type=ClockType.STEADY_TIME))
            try:
                await stopped
            finally:
                self.destroy_timer(timer)
            await self.reset_client.call_async(Empty.Request())
            response.success = True
            response.message = 'World reset, command cleared'
        finally:
            self.clear()
            self.resetting = False
        return response


if __name__ == '__main__':
    rclpy.init()
    try:
        rclpy.spin(Guard())
    except KeyboardInterrupt:
        pass
