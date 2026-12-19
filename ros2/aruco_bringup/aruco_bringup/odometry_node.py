"""odometry_node - /joint_states + /imu -> /odom and the odom > base_footprint TF.

Same method as the scripts: distance from the encoders, heading from the gyro.
It starts at (0, 0, 0) wherever the robot is when it starts.
"""
import math
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry as OdomMsg
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from tf2_ros import TransformBroadcaster

from .motion import COUNTS_TO_RAD, Odometry
from .pico_node import JOINTS


class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')
        p = lambda n, d: self.declare_parameter(n, d).value       # noqa: E731
        self.odo = Odometry(p('fwd_counts_per_mm', 8.34), p('lat_counts_per_mm', 9.45),
                            p('strafe_creep', -0.055))
        self.yaw, self.raw, self.imu_t, self.lost = None, None, 0.0, False
        self.pub = self.create_publisher(OdomMsg, 'odom', 20)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Imu, 'imu', self.on_imu, 50)
        self.create_subscription(JointState, 'joint_states', self.on_wheels, 20)

    def on_imu(self, m):
        raw = 2.0 * math.atan2(m.orientation.z, m.orientation.w)
        if self.yaw is None:
            self.yaw = raw
        else:                               # unwrap
            self.yaw += (raw - self.raw + math.pi) % (2.0 * math.pi) - math.pi
        self.raw, self.imu_t = raw, time.monotonic()

    def on_wheels(self, m):
        if self.yaw is None:
            return                          # gyro not ready yet
        if list(m.name) != JOINTS:
            return
        lost = time.monotonic() - self.imu_t > 0.5
        if lost and not self.lost:
            self.get_logger().error('no IMU data: the heading is frozen, position will be wrong')
        self.lost = lost
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.odo.update([a / COUNTS_TO_RAD for a in m.position], self.yaw, t)
        o, qz, qw = self.odo, math.sin(self.odo.yaw / 2.0), math.cos(self.odo.yaw / 2.0)
        msg = OdomMsg()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = m.header.stamp, 'odom', 'base_footprint'
        msg.pose.pose.position.x, msg.pose.pose.position.y = o.x, o.y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = qz, qw
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = o.vx, o.vy, o.wz
        self.pub.publish(msg)
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = m.header.stamp, 'odom', 'base_footprint'
        tf.transform.translation.x, tf.transform.translation.y = o.x, o.y
        tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
        self.tf.sendTransform(tf)


def main():
    from .run import run
    run(OdometryNode)
