"""lidar_node - LD19 sweeps as /scan (LaserScan, frame 'laser')."""
import math
import time

from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from .drivers.lidar import LidarDriver
from .scan import N_BINS, STEP, sweep_to_ranges


class LidarNode(Node):
    def __init__(self):
        super().__init__('lidar_node')
        p = lambda n, d: self.declare_parameter(n, d).value       # noqa: E731
        self.opt = dict(bias_mm=p('bias_mm', 10.0), min_mm=p('min_mm', 60.0),
                        max_mm=p('max_mm', 3000.0), lidar_fwd_mm=p('lidar_fwd_mm', 82.55))
        port = p('port', '/dev/ttyUSB0')
        self.pub = self.create_publisher(LaserScan, 'scan', 10)
        self.drv = LidarDriver(port=port)
        self.drv.start()
        self.last, self.seen, self.warned = None, time.monotonic(), False
        self.create_timer(0.02, self.tick)
        self.get_logger().info('LiDAR on %s' % port)

    def tick(self):
        st, t = self.drv.get_state(), time.monotonic()
        if st is None or st['timestamp'] == self.last:
            if t - self.seen > 3.0 and not self.warned:
                self.get_logger().error('no LiDAR sweeps: check power and the USB cable')
                self.warned = True
            return
        self.last, self.seen, self.warned = st['timestamp'], t, False
        m = LaserScan()
        # the sweep took ~0.1 s; stamp it at its middle
        m.header.stamp = (self.get_clock().now()
                          - Duration(seconds=t - st['timestamp'] + 0.05)).to_msg()
        m.header.frame_id = 'laser'
        m.angle_min, m.angle_increment = -math.pi, STEP
        m.angle_max = -math.pi + (N_BINS - 1) * STEP
        m.scan_time = 0.1
        m.range_min, m.range_max = self.opt['min_mm'] / 1000.0, self.opt['max_mm'] / 1000.0
        m.ranges, m.intensities = sweep_to_ranges(st['scan'], **self.opt)
        self.pub.publish(m)

    def destroy_node(self):
        self.drv.stop()
        super().destroy_node()


def main():
    from .run import run
    run(LidarNode)
