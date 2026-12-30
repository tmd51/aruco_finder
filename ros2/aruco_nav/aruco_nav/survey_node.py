"""survey_node - drives the survey: finds the tags, then goes back to HOME.

It waits for the localiser to find the walls and for the camera, counts down and
drives. Progress is printed, so SSH is enough. At the end it writes survey.json and
survey_map.png to the run folder and stops the launch.
"""
import json
import math
import os
import threading
import time
from collections import deque

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .survey import IN, VALUES, Survey
from .tracker import table_cfg, wrap

LED = 25                                    # BCM


class Led:
    """The LED on BCM 25. On the Pi 5 the header is the chip labelled pinctrl-rp1;
    which number that chip has depends on the kernel. Claiming pin 25 on another
    chip also works, but lights nothing (20 Dec: no flash in the first runs)."""

    def __init__(self):
        self.set, self.off, self.where, self.lg, self.h = lambda on: None, None, 'not found', None, None
        try:
            import lgpio
        except ImportError:
            self.where = 'lgpio missing'
            return
        chips = []
        for n in range(12):
            try:
                h = lgpio.gpiochip_open(n)
            except Exception:
                continue
            try:                            # (lines, name, label), with a status first on some versions
                label = ' '.join(str(v) for v in lgpio.gpio_get_chip_info(h)[1:])
            except Exception:
                label = ''
            chips.append((0 if 'rp1' in label else 1, n, h, label))
        chips.sort()
        for _, n, h, label in chips:
            if self.set.__name__ == '<lambda>' and self.where == 'not found':
                try:
                    lgpio.gpio_claim_output(h, LED, 0)
                    self.set = lambda on, h=h: lgpio.gpio_write(h, LED, int(on))
                    self.where = 'gpiochip%d (%s)' % (n, label)
                    self.lg, self.h = lgpio, h
                    continue
                except Exception:
                    pass
            try:
                lgpio.gpiochip_close(h)
            except Exception:
                pass

    def reader(self, pin):
        """A function that reads an input pin (pulled down) on the same chip, or None."""
        if self.lg is None:
            return None
        try:
            self.lg.gpio_claim_input(self.h, pin, self.lg.SET_PULL_DOWN)
            return lambda: self.lg.gpio_read(self.h, pin)
        except Exception:
            return None

    def flash(self, s=1.0):
        self.set(True)
        self.off = time.monotonic() + s

    def tick(self):
        if self.off and time.monotonic() > self.off:
            self.set(False)
            self.off = None


class SurveyNode(Node):
    def __init__(self):
        super().__init__('survey_node')
        p = lambda n, d: self.declare_parameter(n, d).value       # noqa: E731
        cfg = table_cfg(p('table', 'test'), p('table_w_in', 0.0), p('table_l_in', 0.0))
        home = (p('home_left_in', 4.5) * IN + 57.2, p('home_rear_in', 3.5) * IN + 95.25, math.pi / 2.0)
        self.run_dir = os.path.expanduser(p('run_dir', '') or '~/aruco_data/ros2/survey')
        os.makedirs(self.run_dir, exist_ok=True)
        try:
            from .camera import CAM_DIR, load
            cam = load(p('cam_dir', CAM_DIR))
        except (OSError, KeyError, ImportError) as e:
            self.get_logger().warning('camera files: %r, using the 23 Oct calibration' % e)
            cam = None
        self.s = Survey(cfg['W'], cfg['L'], home, cam, p('budget_s', 240.0), p('v_forward', 160.0),
                        p('v_side', 85.0), p('v_reverse', 95.0), p('turn_rate', 1.0), p('home_skip_in', 14.0),
                        p('cam_delay_s', 0.2), p('go_home', True), tour=p('tour', True))
        self.wait_for_go, self.go = p('wait', False), False
        self.ready, self.count, self.scans = False, None, deque(maxlen=5)
        self.pic_t = self.scan_t = self.pose_t = self.born = time.monotonic()
        self.have_pic = self.have_scan = False
        self.said, self.next_say, self.nagged, self.over, self.saved = 0, 0.0, 0.0, None, False
        self.late, self.last_tick, self.think_max = 0.0, None, 0.0
        self.led = Led()
        self.get_logger().info('LED on BCM %d: %s' % (LED, self.led.where))
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_plan = self.create_publisher(Path, 'survey_plan', 5)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, 'table_ready', self.on_ready, latched)
        self.create_subscription(PoseStamped, 'table_pose', self.on_pose, 20)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.create_subscription(String, 'tag_pictures', self.on_picture, 10)
        for k in ('left', 'right', 'rear'):
            self.create_subscription(Range, 'tof/' + k, lambda m, n=k: self.s.add_tof(
                n, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.range), 10)
        self.create_service(Trigger, 'survey_start', self.on_start)
        self.create_timer(0.05, self.tick)
        self.alive = True
        threading.Thread(target=self.think, daemon=True).start()

    # ---- inputs
    def on_ready(self, m):
        self.ready = m.data

    def on_start(self, req, res):
        self.go, res.success, res.message = True, True, 'starting when everything is ready'
        return res

    def on_pose(self, m):
        q = m.pose.orientation
        self.s.add_pose(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.position.x * 1000.0,
                        m.pose.position.y * 1000.0, 2.0 * math.atan2(q.z, q.w))
        self.pose_t = time.monotonic()
        while self.scans and self.scans[0][0] <= self.s.poses[-1][0]:
            t, s = self.scans.popleft()
            self.s.add_turn(t, s.ranges, s.angle_min, s.angle_increment, s.scan_time)

    def on_scan(self, m):
        self.scans.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 + m.scan_time / 2.0, m))
        self.have_scan, self.scan_t = True, time.monotonic()

    def on_picture(self, m):
        d = json.loads(m.data)
        self.s.add_picture(d['t'], d['tags'])
        self.have_pic, self.pic_t = True, time.monotonic()

    # ---- planning, on its own thread
    def think(self):
        while self.alive:
            t = time.monotonic()
            if self.s.state in ('search', 'tour', 'home'):
                try:
                    self.s.think()
                except Exception as e:
                    self.get_logger().error('planning failed: %r' % e)
                self.think_max = max(self.think_max, time.monotonic() - t)
            time.sleep(max(0.05, 0.5 - (time.monotonic() - t)))

    # ---- driving, 20 times a second
    def tick(self):
        now, s = time.monotonic(), self.s
        self.led.tick()
        if s.state == 'wait':
            return self.get_ready(now)
        if self.last_tick and s.state in ('search', 'tour', 'home'):
            self.late = max(self.late, now - self.last_tick)
        self.last_tick = now
        m = Twist()
        quiet = [n for n, t, lim in (('position', self.pose_t, 0.4), ('LiDAR', self.scan_t, 0.6),
                                     ('camera', self.pic_t, 2.0)) if now - t > lim]
        if quiet and s.state in ('tour', 'home') and quiet == ['camera']:
            quiet = []                      # not needed on the way back
        if quiet:
            s.speed = 0.0
            if now - self.nagged > 3.0:
                self.get_logger().error('stopped: nothing from the %s' % ' and the '.join(quiet))
                self.nagged = now
        else:
            f, l, w = s.step()
            m.linear.x, m.linear.y, m.angular.z = f / 1000.0, l / 1000.0, float(w)
        self.pub.publish(m)
        self.report()
        if s.state == 'done':
            if self.over is None:
                self.over = now
            elif now - self.over > 0.7:     # standing still
                self.finish()

    def get_ready(self, now):
        log, missing = self.get_logger(), []
        if not self.ready:
            missing.append('the walls (localiser)')
        if not self.have_scan:
            missing.append('the LiDAR')
        if not self.have_pic or now - self.pic_t > 1.0:
            missing.append('the camera')
        if missing or (self.wait_for_go and not self.go):
            self.count = None
            if now - self.nagged > 10.0 and now - self.born > 15.0:
                log.info('waiting for ' + ', '.join(missing) if missing else
                         'ready. Start it with:  ros2 service call /survey_start std_srvs/srv/Trigger')
                self.nagged = now
            return
        if self.count is None:
            self.count, self.said = now + 3.0, 0
            log.info('everything is ready. Driving in 3 s, Ctrl-C to stop')
            self.led.flash(0.5)              # so you can see the LED works
        elif now >= self.count:
            self.s.start()
            self.said = 0
            self.next_say = 10.0
            log.info('GO')

    # ---- telling
    def report(self):
        s, log = self.s, self.get_logger()
        for t, kind, what in s.events[self.said:]:
            self.said += 1
            if kind == 'tag':
                self.led.flash()
                _, x, y, _ = s.tags.seen[what][0]
                log.info('t %3.0f s  TAG %d (%d point%s) at about x %.1f, y %.1f in'
                         % (t, what, VALUES[what], '' if VALUES[what] == 1 else 's', x / IN, y / IN))
            elif kind == 'stop':
                log.warning('t %3.0f s  stopped: %s, planning another way' % (t, what))
            elif kind == 'end' and what.startswith('tour over'):
                log.info('t %3.0f s  TOUR OVER: %s%s' % (t, what[11:], '. Going home' if s.go_home else ''))
            elif kind == 'end':
                log.info('t %3.0f s  SEARCH OVER: %s%s' % (t, what, '' if s.state == 'tour' else
                                                             '. Going home' if s.go_home else ''))
            elif kind == 'tour':
                log.info('t %3.0f s  now driving to each tag and standing on it, to map the race routes' % t)
            elif kind == 'at':
                self.led.flash()
                log.info('t %3.0f s  ON TAG %d (%.1f s from %s)' % (t, what, s.legs[-1]['seconds'], s.legs[-1]['start']))
        t = s.elapsed()
        if t >= self.next_say and s.state == 'search':
            self.next_say = t - t % 10.0 + 10.0
            _, x, y, _ = s.poses[-1]
            log.info('t %3.0f s  at x %4.1f, y %4.1f in, %2.0f %% of the floor searched, %d tags'
                     % (t, x / IN, y / IN, 100 * s.searched(), len(s.tags.estimates())))
        if s.plan is not None and self.pub_plan.get_subscription_count():
            m = Path()
            m.header.frame_id, m.header.stamp = 'map', self.get_clock().now().to_msg()
            for x, y, _ in s.path[::3]:
                q = PoseStamped()
                q.header, q.pose.position.x, q.pose.position.y = m.header, x / 1000.0, y / 1000.0
                m.poses.append(q)
            self.pub_plan.publish(m)

    def save(self):
        if self.saved or self.s.t0 is None:
            return None
        self.saved = True
        r = self.s.result()
        if r['seconds'] is None:
            r.update(seconds=self.s.elapsed(), why='stopped by hand')
        r.update(slowest_plan_s=round(self.think_max, 2), longest_step_gap_s=round(self.late, 3))
        with open(os.path.join(self.run_dir, 'survey.json'), 'w') as fh:
            json.dump(r, fh)
        return r

    def finish(self):
        r, log = self.save(), self.get_logger()
        if r is None:
            return
        _, x, y, a = self.s.poses[-1]
        lines = ['', '=' * 62, '  %s in %.0f s.  %.0f %% of the floor searched, %d pictures, %d stops'
                 % (r['why'], r['seconds'], 100 * r['searched'], r['pictures'], r['stops']), '',
                 '  tag  points      x in     y in    first seen   pictures']
        for e in r['tags']:
            lines.append('   %d     %2d      %6.1f   %6.1f      %4.0f s       %3d'
                         % (e['id'], e['value'], e['x_in'], e['y_in'], e['t_first'] - self.s.t0, e['pictures']))
        if r['legs']:
            lines += ['', '  driven: ' + ',  '.join('%s > %s %.0f s' % (
                'search' if g['start'] == 'search' else g['start'], g['end'], g['seconds']) for g in r['legs'])]
        if r['not_stood_on']:
            lines.append('  NOT reached in the tour: tag %s' % ', '.join(map(str, r['not_stood_on'])))
        if r['seen_once']:
            lines.append('  glimpsed but not confirmed: %s' % ', '.join(map(str, r['seen_once'])))
        lines += ['', '  robot is at: rear %.2f in from the south wall, left side %.2f in from the west wall'
                  % ((y - 95.25) / IN, (x - 57.2) / IN),
                  '  heading %+.1f deg from North (check these with a ruler)' % math.degrees(wrap(a - math.pi / 2.0)),
                  '  saved in %s' % self.run_dir, '=' * 62]
        log.info('\n'.join(lines))
        try:
            from .survey_plot import plot
            plot(r, os.path.join(self.run_dir, 'survey_map.png'))
        except Exception as e:
            log.warning('no picture: %r' % e)
        raise ExternalShutdownException()   # ends this node, and with it the launch

    def destroy_node(self):
        self.alive = False
        try:
            self.pub.publish(Twist())
            self.led.set(False)
        except Exception:
            pass
        self.save()                         # Ctrl-C half way keeps what it had
        super().destroy_node()


def main():
    from aruco_bringup.run import run
    run(SurveyNode)
