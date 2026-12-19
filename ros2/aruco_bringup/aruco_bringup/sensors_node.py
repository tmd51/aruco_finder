"""sensors_node - IMU and the three ToF sensors.

One node because they share the I2C bus, and the ToFs must start before the IMU
(19 Nov: the other order failed with error 121). The robot must be STILL for the
first seconds, while the gyro's zero is measured.

/imu: orientation holds yaw only (counter-clockwise, starts at 0).
/tof/left, /tof/right, /tof/rear: Range in metres, inf when nothing is seen.
"""
import math
import time

from rclpy.node import Node
from sensor_msgs.msg import Imu, Range

from .drivers import imu as imu_mod
from .drivers.tof import ToFArray


class SensorsNode(Node):
    def __init__(self):
        super().__init__('sensors_node')
        p = lambda n, d: self.declare_parameter(n, d).value       # noqa: E731
        self.long = p('tof_reads_long_mm', 15.0)
        self.max_mm = p('tof_max_mm', 300.0)
        bias_s = p('gyro_bias_s', 8.0)
        self.imu = self.tof = None
        self.pub_imu = self.create_publisher(Imu, 'imu', 50)
        self.pub_tof = {k: self.create_publisher(Range, 'tof/' + k, 10) for k in ('left', 'right', 'rear')}
        log = self.get_logger()
        for n in (1, 2, 3):
            tof = ToFArray()
            try:
                tof.start()
                self.tof = tof
                if tof.missing():
                    log.warning('ToF missing: %s' % tof.missing())
                break
            except Exception as e:
                log.warning('ToF start %d of 3 failed: %s' % (n, e))
                time.sleep(0.5)
        if self.tof is None:
            log.error('no ToF sensors, carrying on without them')
        log.info('measuring the gyro zero for %.0f s, keep the robot still' % bias_s)
        imu_mod.GYRO_ZERO_THRESH = 0.0      # as heading_hold needs
        try:
            self.imu = imu_mod.IMU(auto_bias_s=bias_s)
            self.imu.start()
        except Exception:
            if self.tof:
                self.tof.stop()             # release XSHUT and the bus
            raise
        info = self.imu.bias_info()
        if info.get('source') == 'measured':
            log.info('ready, gyro zero %.3f deg/s' % info['bias_deg_s'][2])
        else:
            log.error('the robot moved while the gyro zero was measured: heading will '
                      'drift. Restart with the robot still.')
        self.tof_t, self.imu_bad = 0.0, False
        self.create_timer(0.02, self.tick_imu)
        if self.tof:
            self.create_timer(0.05, self.tick_tof)

    def tick_imu(self):
        s = self.imu.get_state()
        if s['error']:
            if not self.imu_bad:
                self.get_logger().error('IMU read error: %s' % s['error'])
            self.imu_bad = True
            return                          # odometry notices the silence
        self.imu_bad = False
        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'imu_link'
        yaw = -math.radians(s['heading'])   # the driver counts clockwise
        m.orientation.z, m.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        m.orientation_covariance[0] = m.orientation_covariance[4] = 1e3    # roll, pitch not measured
        m.orientation_covariance[8] = 1e-4
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = s['gyro']
        m.linear_acceleration_covariance[0] = -1.0                         # not provided
        self.pub_imu.publish(m)

    def tick_tof(self):
        s = self.tof.get_state()
        if s['timestamp'] == self.tof_t:
            return
        self.tof_t = s['timestamp']
        stamp = self.get_clock().now().to_msg()
        for k, pub in self.pub_tof.items():
            v = s[k + '_mm']
            m = Range()
            m.header.stamp, m.header.frame_id = stamp, 'tof_' + k
            m.radiation_type, m.field_of_view = Range.INFRARED, math.radians(18.0)
            m.min_range, m.max_range = 0.0, self.max_mm / 1000.0
            d = None if v is None else max(0.0, v - self.long)
            m.range = math.inf if d is None or d > self.max_mm else d / 1000.0
            pub.publish(m)

    def destroy_node(self):
        if self.imu:
            self.imu.stop()
        if self.tof:
            self.tof.stop()
        super().destroy_node()


def main():
    from .run import run
    run(SensorsNode)
