"""localiser_node - where the robot is on the table.

Publishes the map > odom TF, /table_pose and /table_path. 'map' is the table:
x East, y North, metres from the inside of the SW corner. Start the robot at HOME
facing North.

It also writes ~/aruco_data/ros2/<run>/compare.csv: this localiser, the wheels
alone, and slam_toolbox, side by side. slam_toolbox is not used for anything yet.
"""
import csv
import math
import os
from collections import deque

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Point, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan, Range
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker

from .tracker import Tracker, compose, table_cfg, wrap


def secs(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return 2.0 * math.atan2(q.z, q.w)


class LocaliserNode(Node):
    def __init__(self):
        super().__init__('localiser_node')
        p = lambda n, d: self.declare_parameter(n, d).value       # noqa: E731
        self.cfg = table_cfg(p('table', 'test'), p('table_w_in', 0.0), p('table_l_in', 0.0))
        self.home = (p('home_left_in', 4.5) * 0.0254 + 0.0572,
                     p('home_rear_in', 3.5) * 0.0254 + 0.09525, math.pi / 2.0)
        run = p('run_dir', '')
        self.k, self.start, self.waiting = Tracker(self.cfg), None, deque(maxlen=5)
        self.t0, self.lost, self.homed = None, {'x': False, 'y': False}, False
        self.slam, self.past, self.stamp = None, deque(maxlen=200), None
        self.tf, self.static = TransformBroadcaster(self), StaticTransformBroadcaster(self)
        self.pub = self.create_publisher(PoseStamped, 'table_pose', 10)
        self.pub_path = self.create_publisher(Path, 'table_path', 5)
        self.path = Path()
        self.path.header.frame_id = 'map'
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_table = self.create_publisher(Marker, 'table_outline', latched)
        self.pub_ready = self.create_publisher(Bool, 'table_ready', latched)
        self.outline()
        self.create_subscription(Odometry, 'odom', self.on_odom, 50)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        for side in ('left', 'right', 'rear'):
            self.create_subscription(Range, 'tof/' + side, lambda m, s=side: self.k.add_tof(
                s, secs(m.header.stamp), m.range), 10)
        self.create_subscription(PoseWithCovarianceStamped, 'pose', self.on_slam, 10)
        self.file = self.csv = None
        if run:
            os.makedirs(os.path.expanduser(run), exist_ok=True)
            self.file = open(os.path.join(os.path.expanduser(run), 'compare.csv'), 'w', newline='')
            self.csv = csv.writer(self.file)
            self.csv.writerow(['source', 't', 'x', 'y', 'yaw_deg', 'loc_x', 'loc_y', 'loc_yaw_deg', 'fix_x', 'fix_y'])
        self.create_timer(0.05, self.tick)
        self.create_timer(1.0, self.watch)
        self.get_logger().info('HOME is x %.1f in, y %.1f in, facing North. Table %.1f x %.1f in'
                               % (self.home[0] / 0.0254, self.home[1] / 0.0254,
                                  self.cfg['W'] / 25.4, self.cfg['L'] / 25.4))

    # ---- inputs
    def on_odom(self, m):
        t, q = secs(m.header.stamp), m.pose.pose
        self.stamp = m.header.stamp
        self.k.add_odom(t, q.position.x, q.position.y, self.unwrap(yaw_of(q.orientation)))
        if self.start is None:
            self.k.set_pose(self.home)
            self.start, self.t0 = self.k.off, t

    def unwrap(self, yaw):
        if self.k.odom:
            last = self.k.odom[-1][3]
            return last + wrap(yaw - last)
        return yaw

    def on_scan(self, m):
        self.waiting.append(m)

    def on_slam(self, m):
        if self.start is None:
            return
        t, q = secs(m.header.stamp), m.pose.pose
        s = compose(self.start, (q.position.x, q.position.y, yaw_of(q.orientation)))
        self.slam = t
        if self.past:
            self.write('slam', t, s, min(self.past, key=lambda r: abs(r[0] - t))[1])

    # ---- work
    def tick(self):
        if self.start is None:
            return
        while self.waiting:
            m = self.waiting[0]
            t_end = secs(m.header.stamp) + m.scan_time / 2.0
            if not self.k.odom_covers(t_end):
                if self.k.odom[-1][0] < t_end - 1.0:
                    self.waiting.popleft()          # odometry stopped: don't pile up
                    continue
                break
            self.waiting.popleft()
            self.k.add_turn(t_end, m.ranges, m.angle_min, m.angle_increment, m.scan_time)
        t, pose, stamp = self.k.odom[-1][0], self.k.pose(), self.get_clock().now()
        self.tf.sendTransform(self.transform('map', 'odom', (stamp + Duration(seconds=0.1)).to_msg(), self.k.off))
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = self.stamp, 'map'      # when it was there
        ps.pose.position.x, ps.pose.position.y = pose[0], pose[1]
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(pose[2] / 2.0), math.cos(pose[2] / 2.0)
        self.pub.publish(ps)
        if not self.past or t > self.past[-1][0]:
            self.past.append((t, pose))
            self.write('wheels', t, compose(self.start, self.k.odom[-1][1:]), pose)
        last = self.path.poses[-1].pose.position if self.path.poses else None
        if last is None or math.hypot(last.x - pose[0], last.y - pose[1]) > 0.02:
            self.path.poses.append(ps)
            self.path.header.stamp = ps.header.stamp
            self.pub_path.publish(self.path)

    def watch(self):
        if self.t0 is None:
            return
        now, log = self.k.odom[-1][0], self.get_logger()
        if now - self.t0 < 2.0:
            return
        fix = self.k.t_fix
        if not self.homed:
            if fix['x'] and fix['y']:
                x, y, a = self.k.pose()
                log.info('found the walls: x %.1f in, y %.1f in, %+.1f deg from North. Ready to drive.'
                         % (x / 0.0254, y / 0.0254, math.degrees(wrap(a - math.pi / 2.0))))
                self.homed = True
                self.pub_ready.publish(Bool(data=True))
                # slam_toolbox's map begins where the odometry began: line it up with
                # the pose the walls gave, not with where HOME was supposed to be
                self.start = self.k.off
                self.static.sendTransform(self.transform('map', 'slam_map', self.get_clock().now().to_msg(), self.start))
            elif now - self.t0 > 6.0 and not self.lost['x']:
                self.static.sendTransform(self.transform('map', 'slam_map', self.get_clock().now().to_msg(), self.start))
                log.error('the walls are not where they should be from HOME. Check the placement and start again.')
                self.lost['x'] = True
            return
        for ax in ('x', 'y'):
            bad = now - fix[ax] > 6.0
            if bad and not self.lost[ax]:
                log.warning('no wall fix in %s for 6 s, running on wheels and gyro' % ax)
            self.lost[ax] = bad

    # ---- helpers
    def write(self, src, t, p, loc):
        if self.csv:
            f = self.k.t_fix
            self.csv.writerow([src, '%.3f' % t] + ['%.4f' % v for v in (p[0], p[1], math.degrees(wrap(p[2])),
                              loc[0], loc[1], math.degrees(wrap(loc[2])))]
                              + ['' if f[a] is None else '%.2f' % (t - f[a]) for a in 'xy'])

    @staticmethod
    def transform(parent, child, stamp, p):
        m = TransformStamped()
        m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, parent, child
        m.transform.translation.x, m.transform.translation.y = p[0], p[1]
        m.transform.rotation.z, m.transform.rotation.w = math.sin(p[2] / 2.0), math.cos(p[2] / 2.0)
        return m

    def outline(self):
        m, w, h = Marker(), self.cfg['W'] / 1000.0, self.cfg['L'] / 1000.0
        m.header.frame_id, m.ns, m.type, m.action = 'map', 'table', Marker.LINE_STRIP, Marker.ADD
        m.pose.orientation.w, m.scale.x = 1.0, 0.008
        m.color.r = m.color.g = m.color.b = m.color.a = 1.0
        m.points = [Point(x=x, y=y, z=0.0) for x, y in ((0.0, 0.0), (w, 0.0), (w, h), (0.0, h), (0.0, 0.0))]
        self.pub_table.publish(m)

    def destroy_node(self):
        if self.file:
            self.file.close()
        super().destroy_node()


def main():
    from aruco_bringup.run import run
    run(LocaliserNode)
