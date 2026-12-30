"""race_node - the 150 s race from the newest survey.

Loads survey.json (the newest one with a tour, or the run folder given), works out
leg times and the best plan, prints them, and waits for the start: the JSumo
signal on BCM 24 (LOW -> HIGH = go, HIGH -> LOW = stop), or start:=now. Touches,
banks and the score are printed as they happen; race.json and race_map.png go to
the run folder at the end.
"""
import glob
import json
import math
import os
import threading
import time
from collections import deque

from geometry_msgs.msg import PoseStamped, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Bool

from .race import Race
from .survey import IN, VALUES
from .survey_node import LED, Led
from .tracker import table_cfg, wrap

JSUMO = 24                                  # BCM, header pin 18


def newest_survey(root='~/aruco_data/ros2'):
    for d in sorted(glob.glob(os.path.join(os.path.expanduser(root), 'survey_*')), reverse=True):
        f = os.path.join(d, 'survey.json')
        if os.path.exists(f):
            with open(f) as fh:
                r = json.load(fh)
            if r.get('seen') and len(r.get('tags', [])) > 0:
                return f, r
    return None, None


class RaceNode(Node):
    def __init__(self):
        super().__init__('race_node')
        p = lambda n, d: self.declare_parameter(n, d).value       # noqa: E731
        log = self.get_logger()
        cfg = table_cfg(p('table', 'test'), p('table_w_in', 0.0), p('table_l_in', 0.0))
        home = (p('home_left_in', 4.5) * IN + 57.2, p('home_rear_in', 3.5) * IN + 95.25, math.pi / 2.0)
        self.run_dir = os.path.expanduser(p('run_dir', '') or '~/aruco_data/ros2/race')
        os.makedirs(self.run_dir, exist_ok=True)
        src = p('survey', '')
        if src:
            src = os.path.expanduser(src)
            src = os.path.join(src, 'survey.json') if os.path.isdir(src) else src
            with open(src) as fh:
                survey = json.load(fh)
        else:
            src, survey = newest_survey()
        if survey is None:
            raise RuntimeError('no survey.json with a map found in ~/aruco_data/ros2: run the survey first')
        if abs(survey['table_mm'][0] - cfg['W']) > 5 or abs(survey['table_mm'][1] - cfg['L']) > 5:
            raise RuntimeError('the survey was on a %.1f x %.1f in table, this is %.1f x %.1f'
                               % (survey['table_mm'][0] / IN, survey['table_mm'][1] / IN, cfg['W'] / IN, cfg['L'] / IN))
        self.s = Race(survey, home, p('race_s', 150.0), p('margin_s', 6.0), p('touch_s', 1.0),
                      p('scale', 0.0) or None, v_fwd=p('v_forward', 160.0), v_side=p('v_side', 85.0),
                      v_rev=p('v_reverse', 95.0), turn_rate=p('turn_rate', 1.0))
        t0 = time.monotonic()
        self.s.prepare()
        pts, route = self.s.forecast()
        s = self.s
        lines = ['', '=' * 62, '  survey: %s' % src, '  tags: ' + ',  '.join(
            '%d (%d pt%s) at %.1f, %.1f in' % (t, VALUES[t], '' if VALUES[t] == 1 else 's', s.pos[t][0] / IN,
                                               s.pos[t][1] / IN) for t in s.ids),
                 '  seconds between places (scale %.2f from %d measured legs):' % (s.scale, s.scale_from),
                 '            ' + ''.join('%7s' % n for n in ['HOME'] + s.ids)]
        for i, row in enumerate(s.T):
            lines.append('  %8s  ' % (['HOME'] + s.ids)[i] + ''.join(
                '%7s' % ('-' if i == j else 'x' if not math.isfinite(v) else '%.0f' % v) for j, v in enumerate(row)))
        if s.specks:
            lines.append('  (%d small wall specks in the survey map ignored)' % s.specks)
        cut = [str(t) for t in s.ids if not math.isfinite(s.T[0][s.ids.index(t) + 1])]
        if cut:
            lines.append('  NO ROUTE from HOME to tag %s on the survey map' % ', '.join(cut))
        lines += ['  plan: HOME > %s  =  %d points' % (' > '.join(map(str, route)), pts),
                  '  (worked out in %.1f s)' % (time.monotonic() - t0), '=' * 62]
        log.info('\n'.join(lines))
        if pts == 0:
            log.warning('no points can be banked in %.0f s on this map' % s.race_s)
        self.mode = p('start', 'jsumo')
        self.led = Led()
        self.jsumo = self.led.reader(JSUMO) if self.mode == 'jsumo' else None
        if self.mode == 'jsumo' and self.jsumo is None:
            raise RuntimeError('cannot read the JSumo pin (BCM %d). Use start:=now to start without it' % JSUMO)
        log.info('LED on BCM %d: %s. Start: %s' % (LED, self.led.where,
                                                   'JSumo on BCM %d' % JSUMO if self.jsumo else '3 s countdown'))
        self.ready, self.count, self.scans, self.armed = False, None, deque(maxlen=5), False
        self.scan_t = self.pose_t = self.born = time.monotonic()
        self.have_scan, self.said, self.nagged, self.over, self.saved = False, 0, 0.0, None, False
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, 'table_ready', lambda m: setattr(self, 'ready', m.data), latched)
        self.create_subscription(PoseStamped, 'table_pose', self.on_pose, 20)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        for k in ('left', 'right', 'rear'):
            self.create_subscription(Range, 'tof/' + k, lambda m, n=k: self.s.add_tof(
                n, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.range), 10)
        self.create_timer(0.05, self.tick)
        self.alive = True
        threading.Thread(target=self.think, daemon=True).start()

    def on_pose(self, m):
        q = m.pose.orientation
        self.s.add_pose(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.position.x * 1000.0,
                        m.pose.position.y * 1000.0, 2.0 * math.atan2(q.z, q.w))
        self.pose_t = time.monotonic()
        while self.scans and self.scans[0][0] <= self.s.poses[-1][0]:
            t, sc = self.scans.popleft()
            self.s.add_turn(t, sc.ranges, sc.angle_min, sc.angle_increment, sc.scan_time)

    def on_scan(self, m):
        self.scans.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 + m.scan_time / 2.0, m))
        self.have_scan, self.scan_t = True, time.monotonic()

    def think(self):
        while self.alive:
            t = time.monotonic()
            if self.s.state == 'race':
                try:
                    self.s.think()
                except Exception as e:
                    self.get_logger().error('planning failed: %r' % e)
            time.sleep(max(0.05, 0.4 - (time.monotonic() - t)))

    def tick(self):
        now, s, log = time.monotonic(), self.s, self.get_logger()
        self.led.tick()
        if s.state == 'wait':
            return self.get_ready(now)
        if self.jsumo and s.state == 'race' and not self.jsumo():
            s.finish_race('stopped by the JSumo signal')
        m = Twist()
        quiet = [n for n, t, lim in (('position', self.pose_t, 0.4), ('LiDAR', self.scan_t, 0.6)) if now - t > lim]
        if quiet:
            s.speed = 0.0
            if now - self.nagged > 3.0:
                log.error('stopped: nothing from the %s' % ' and the '.join(quiet))
                self.nagged = now
        else:
            f, l, w = s.step()
            m.linear.x, m.linear.y, m.angular.z = f / 1000.0, l / 1000.0, float(w)
        self.pub.publish(m)
        self.report()
        if s.state == 'done':
            if self.over is None:
                self.over = now
            elif now - self.over > 0.5:
                self.finish()

    def get_ready(self, now):
        log, missing = self.get_logger(), []
        if not self.ready:
            missing.append('the walls (localiser)')
        if not self.have_scan:
            missing.append('the LiDAR')
        if missing:
            if now - self.nagged > 10.0 and now - self.born > 15.0:
                log.info('waiting for ' + ', '.join(missing))
                self.nagged = now
            return
        _, x, y, a = self.s.poses[-1]
        if math.hypot(x - self.s.home[0], y - self.s.home[1]) > 40.0 or abs(wrap(a - math.pi / 2.0)) > 0.1:
            if now - self.nagged > 5.0:
                log.warning('not at HOME: %.1f, %.1f in, %+.0f deg. Put it at HOME facing North'
                            % (x / IN, y / IN, math.degrees(wrap(a - math.pi / 2.0))))
                self.nagged = now
            return
        if self.jsumo:
            if not self.armed:
                if self.jsumo():
                    if now - self.nagged > 5.0:
                        log.warning('the JSumo signal is already HIGH: switch it off, then on to start')
                        self.nagged = now
                    return
                self.armed = True
                self.led.flash(0.5)
                log.info('READY. Waiting for the JSumo start signal')
            if self.jsumo():
                self.go()
            return
        if self.count is None:
            self.count = now + 3.0
            self.led.flash(0.5)
            log.info('READY. Racing in 3 s, Ctrl-C to stop')
        elif now >= self.count:
            self.go()

    def go(self):
        self.s.start()
        self.get_logger().info('GO')

    def report(self):
        s, log = self.s, self.get_logger()
        for t, kind, what in s.events[self.said:]:
            self.said += 1
            if kind == 'touch':
                self.led.set(False)         # a short dark gap keeps touches apart
                self.led.off = None
                threading.Timer(0.25, lambda: self.led.flash(1.0)).start()
                log.info('t %5.1f s  TOUCH tag %d  (+%d, %d out on the table)' % (t, what, VALUES[what], s.trip))
            elif kind == 'bank':
                log.info('t %5.1f s  HOME: banked %d, total %d' % (t, what, s.banked))
            elif kind == 'next':
                log.info('t %5.1f s  next: %s   (plan %s = %d more)' % (t, what, ' > '.join(map(str, s.route)),
                                                                        s.plan_pts))
            elif kind == 'divert':
                log.warning('t %5.1f s  going %s' % (t, what))
            elif kind == 'stop':
                log.warning('t %5.1f s  %s' % (t, what))
            elif kind == 'end':
                log.info('t %5.1f s  RACE OVER: %s' % (t, what))

    def save(self):
        if self.saved or self.s.t0 is None:
            return None
        self.saved = True
        r = self.s.result()
        if r['seconds'] is None:
            r.update(seconds=self.s.elapsed(), why='stopped by hand')
        with open(os.path.join(self.run_dir, 'race.json'), 'w') as fh:
            json.dump(r, fh)
        return r

    def finish(self):
        r, log = self.save(), self.get_logger()
        if r is None:
            return
        log.info('\n'.join(['', '=' * 62, '  SCORE %d   (%s at %.0f s)' % (r['banked'], r['why'], r['seconds']),
                            '  touches: ' + ', '.join('%d at %.0f s' % (t, s) for s, t in r['touches']),
                            '  banked: ' + ', '.join('%d at %.0f s' % (p, s) for s, p in r['banks']),
                            '  lost on the table: %d' % r['out_on_table'], '  saved in %s' % self.run_dir, '=' * 62]))
        try:
            from .survey_plot import plot
            q = dict(self.s.survey, path=r['path'], why='race: %d points' % r['banked'], seconds=r['seconds'], searched=None)
            plot(q, os.path.join(self.run_dir, 'race_map.png'))
        except Exception as e:
            log.warning('no picture: %r' % e)
        raise ExternalShutdownException()

    def destroy_node(self):
        self.alive = False
        try:
            self.pub.publish(Twist())
            self.led.set(False)
        except Exception:
            pass
        self.save()
        super().destroy_node()


def main():
    from aruco_bringup.run import run
    run(RaceNode)
