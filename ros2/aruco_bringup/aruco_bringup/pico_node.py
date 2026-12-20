"""pico_node - the only program that talks to the Pico.

/cmd_vel (Twist, m/s and rad/s)  ->  motor duty, ramped, 20 Hz
encoder counts                   ->  /joint_states (wheel angles, rad)
The robot stops when /cmd_vel goes quiet for cmd_timeout_s.
heading_hold: on a straight move or strafe, the heading from /odom is kept.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .motion import COUNTS_TO_RAD, EncoderFilter, HeadingHold, ramp, twist_to_duty
from .pico_link import PicoLink, port_holders

JOINTS = ['lt_frt_axle_to_lt_frt_wheel', 'rt_frt_axle_to_rt_frt_wheel',
          'lt_rear_axle_to_lt_rear_wheel', 'rt_rear_axle_to_rt_rear_wheel']
HZ = 20.0


def clamp(v, lim):
    return max(-lim, min(lim, v))


class PicoNode(Node):
    def __init__(self):
        super().__init__('pico_node')
        p = lambda n, d: self.declare_parameter(n, d).value       # noqa: E731
        port = p('port', '/dev/ttyACM0')
        self.lim = (p('max_vx', 0.20), p('max_vy', 0.15), p('max_wz', 0.8))
        self.acc = (p('acc_vx', 0.30), p('acc_vy', 0.30), p('acc_wz', 3.0))
        self.brake = p('brake_factor', 2.0)     # slow down this much faster than speed up
        self.max_duty = p('max_duty', 0.60)
        self.timeout = p('cmd_timeout_s', 0.3)
        self.hold = HeadingHold() if p('heading_hold', True) else None
        self.yaw, self.rate, self.yaw_t = None, 0.0, 0.0
        busy = port_holders(port)
        if busy:
            raise RuntimeError('%s is in use by %s. Close it first.' % (port, ', '.join(busy)))
        self.want, self.now, self.cmd_t = [0.0] * 3, [0.0] * 3, 0.0
        self.filt, self.restarts, self.quiet, self.started = EncoderFilter(), 0, False, time.monotonic()
        self.pub = self.create_publisher(JointState, 'joint_states', 20)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        if self.hold:
            self.create_subscription(Odometry, 'odom', self.on_heading, 20)
        self.link = PicoLink(port, self.on_odom)
        self.create_timer(1.0 / HZ, self.tick)
        self.get_logger().info('Pico on %s' % port)

    def on_cmd(self, m):
        self.want = [clamp(v, lim) for v, lim in zip((m.linear.x, m.linear.y, m.angular.z), self.lim)]
        self.cmd_t = time.monotonic()

    def on_heading(self, m):
        q = m.pose.pose.orientation
        self.yaw, self.rate, self.yaw_t = 2.0 * math.atan2(q.z, q.w), m.twist.twist.angular.z, time.monotonic()

    def tick(self):
        t = time.monotonic()
        target = self.want if t - self.cmd_t < self.timeout else [0.0] * 3
        silent = self.link.age() > 1.0
        if silent:                          # no encoders: don't drive blind
            target = self.now = [0.0] * 3
        self.now = [ramp(n, g, a / HZ * (self.brake if abs(g) < abs(n) else 1.0))
                    for n, g, a in zip(self.now, target, self.acc)]
        go = self.now
        if self.hold:
            wz = self.hold.update(*target, self.yaw if t - self.yaw_t < 0.3 else None, self.rate, t)
            if wz != target[2]:             # correcting: skip the turn ramp
                go = (go[0], go[1], wz)
        self.link.set_duty(*twist_to_duty(*go, max_duty=self.max_duty))
        if silent and not self.quiet and t - self.started > 8.0:
            self.get_logger().error('no encoder data from the Pico, motors held at zero. '
                                    'Try: mpremote connect /dev/ttyACM0 reset   (%s)' % self.link.error)
            self.quiet = True
        elif self.quiet and not silent:
            self.get_logger().info('Pico is talking again')
            self.quiet = False

    def on_odom(self, msg, t):
        enc = self.filt.update(msg.get('enc'), t)
        if self.filt.restarts != self.restarts:
            self.restarts = self.filt.restarts
            self.get_logger().warning('the Pico restarted, odometry carries on')
        if enc is None or not rclpy.ok():
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = JOINTS
        js.position = [e * COUNTS_TO_RAD for e in enc]
        self.pub.publish(js)

    def destroy_node(self):
        self.link.close()
        super().destroy_node()


def main():
    from .run import run
    run(PicoNode)
