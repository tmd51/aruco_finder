#!/usr/bin/env python3
"""
race_runner.py — run the accepted race plan
============================================
Loads the race_plan.json that circle_survey.py writes when you answer [a]ccept,
waits at HOME for the start, and drives the plan with the same moves the survey
used (LiDAR wall stops, side-wall line hold, heading hold with gyro-drift removal).

At every circle: stop, LED on (stays on 5 s), 1 s touch, then on to the next.
Finish: back home and banked, the LED blinks fast for 3 s, then goes off.
Before heading for each circle it checks the 150 s clock: if that circle plus the
trip home would not fit, it goes straight home instead so the points still count.

    python3 race_runner.py                    # newest race_plan.json in ~/aruco_data
    python3 race_runner.py --plan PATH        # a particular plan
    python3 race_runner.py --dry-run          # show the plan and the moves, no motors
    python3 race_runner.py --sim              # desk simulation (survey_sim.py)

    python3 race_runner.py --start jsumo      # wait for the JSumo start module

Start: Enter, or with --start jsumo the start module on GPIO 24 (header pin 18):
       LOW = waiting, LOW->HIGH = GO, back to LOW during the race = STOP.
Stop:  SPACE BAR (Ctrl-C backup) stops the motors at once.

Everything is logged to ~/aruco_data/race_<stamp>/ (log.jsonl, race.json).
"""

import argparse
import glob
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import circle_survey as cs                       # noqa: E402

RACE_VERSION = "race-runner-v5-oct24"
START_PIN_BCM = 24      # JSumo start module signal -> GPIO 24 (header pin 18); powered from 3V3
SAFETY_S = 2.0          # extra seconds kept in hand when deciding "one more circle?"
FINISH_LED_S = 3.0      # finish: fast blink this long, then LED off
FINISH_BLINK_HZ = 8.0


# ----------------------------------------------------------------------------
# JSumo start module
# ----------------------------------------------------------------------------

class StartSwitch:
    """JSumo-style start module on one GPIO, input with pull-down:
    LOW = waiting, LOW->HIGH = start, HIGH->LOW during the race = stop."""

    def __init__(self, bcm=START_PIN_BCM):
        self.bcm = bcm
        self.read = None
        try:
            import board
            import digitalio
            pin = digitalio.DigitalInOut(getattr(board, "D%d" % bcm))
            pin.direction = digitalio.Direction.INPUT
            pin.pull = digitalio.Pull.DOWN
            self._pin = pin
            self.read = lambda: bool(pin.value)
        except Exception:
            import lgpio
            for chip in (0, 4):
                try:
                    h = lgpio.gpiochip_open(chip)
                    lgpio.gpio_claim_input(h, bcm, lgpio.SET_PULL_DOWN)
                    self.read = lambda h=h: bool(lgpio.gpio_read(h, bcm))
                    break
                except Exception:
                    continue
        if self.read is None:
            raise RuntimeError("cannot open GPIO %d for the start module" % bcm)

    def steady(self, level, seconds):
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            if self.read() != level:
                return False
            time.sleep(0.005)
        return True

    def wait_start(self):
        print("  JSumo start on GPIO %d (header pin 18)." % self.bcm, flush=True)
        if self.read():
            print("  start signal is already HIGH — reset the start module (Ctrl-C to quit)",
                  flush=True)
            while not self.steady(False, 0.3):
                time.sleep(0.05)
        print("  ARMED — waiting for the start signal (Ctrl-C to quit) ...", flush=True)
        while True:
            if self.read() and self.steady(True, 0.03):
                return
            time.sleep(0.005)

    def watch_stop(self, survey):
        """During the race: start module goes LOW (stop command) -> stop the robot."""
        import threading

        def loop():
            while not survey.abort_flag and not getattr(self, "done", False):
                if not self.read() and self.steady(False, 0.05):
                    print("\n  JSumo STOP signal", flush=True)
                    survey.abort_flag = True
                    return
                time.sleep(0.01)
        threading.Thread(target=loop, daemon=True).start()


# ----------------------------------------------------------------------------
# plan loading
# ----------------------------------------------------------------------------

def newest_plan(data_dir=None):
    found = glob.glob(os.path.join(data_dir or cs.DATA_DIR_DEFAULT, "survey_*", "race_plan.json"))
    return max(found, key=os.path.getmtime) if found else None


def load_plan(path, smap, graph, msgs):
    """Rebuild every move from the map (start/end points are needed for the wall
    stops and line holds) and take each move's speed from the accepted plan."""
    with open(path) as fh:
        plan = json.load(fh)
    places, legs = cs.race_legs(smap, graph, None)
    seq = plan["sequence"]
    saved = plan.get("moves", [])
    route = []                                    # list of (frm, to, [Move])
    k = 0
    for a, b in zip(seq, seq[1:]):
        mvs = legs.get((a, b))
        if not mvs:
            msgs.add("PLAN_MAP", "REFUSE", "no path %s > %s on this map" % (a, b))
            return None
        for mv in mvs:
            if k >= len(saved):
                msgs.add("PLAN_MAP", "REFUSE", "plan file has fewer moves than the map gives")
                return None
            s = saved[k]
            k += 1
            if (s["frm"], s["to"]) != (a, b) or s["key"] != mv.key or abs(s["mm"] - mv.mm) > 2.0:
                msgs.add("PLAN_MAP", "REFUSE",
                         "map changed since the survey: plan says %s %s %.0f mm, map %s %s %.0f mm"
                         % (s["label"], s["key"], s["mm"], mv.label, mv.key, mv.mm))
                return None
            mv.race_code = s["speed"]
        route.append((a, b, mvs))
    # legs the plan doesn't drive (e.g. the early trip home) use the plan's speeds
    # too, not column D: same move label if the plan has it, else the plan's speed
    # for that axis
    by_label, by_axis = {}, {}
    for _, _, mvs in route:
        for mv in mvs:
            by_label[(mv.label, mv.key)] = mv.race_code
            by_axis.setdefault(mv.axis, []).append(mv.race_code)
    for (a, b), mvs in legs.items():
        if any(r[2] is mvs for r in route):
            continue
        for mv in mvs:
            if (mv.label, mv.key) in by_label:
                mv.race_code = by_label[(mv.label, mv.key)]
            elif by_axis.get(mv.axis):
                v = by_axis[mv.axis]
                mv.race_code = max(set(v), key=v.count)
    return dict(plan=plan, route=route, legs=legs, places=places,
                values=plan.get("values") or {t["name"]: t["value"] for t in smap.targets})


def speed_factor(plan_path):
    """How much slower the real return moves were than the model, from the survey
    run that made this plan (result.json beside it). 1.0 if unknown."""
    res = os.path.join(os.path.dirname(plan_path), "result.json")
    try:
        with open(res) as fh:
            r = json.load(fh)
    except Exception:
        return 1.0, "no result.json — using the model"
    real = model = 0.0
    for s in r.get("segments", []):
        if s.get("phase") != "return":
            continue
        ax = "Y" if s.get("axis") == "forward" else "X"
        duty = cs.code_to_duty(s.get("speed_used"))
        if not duty:
            continue
        real += s["time_s"]
        model += cs.model_move_time(s["distance_planned_mm"], ax, duty) + cs.RACE_CORNER_S
    if model <= 0:
        return 1.0, "no return moves in result.json — using the model"
    f = max(0.8, real / model)
    return f, "survey return took %.1f s vs model %.1f s -> x%.2f" % (real, model, f)


def leg_seconds(mvs, factor):
    t = 0.0
    for m in mvs:
        t += cs.model_move_time(m.mm, m.axis, cs.code_to_duty(m.race_code) or 0.35)
        t += cs.RACE_CORNER_S
    return t * factor


# ----------------------------------------------------------------------------
# the race
# ----------------------------------------------------------------------------

class Race:
    def __init__(self, survey, P, factor, msgs, log, race_s=cs.RACE_S):
        self.s = survey
        self.P = P
        self.factor = factor
        self.msgs = msgs
        self.log = log
        self.race_s = race_s
        self.banked = 0
        self.collected = 0
        self.trip_max = 0
        self.trip_mask = set()
        self.last_circle = None
        self.grand_done = False
        self.parts = dict(circles=0, base=0, grand_tour=0)
        self.touches = []
        self.moves = []
        self.at = "HOME"
        self.end_reason = "complete"
        self.t0 = None
        self.went_home_early = False
        self.replan_on = True
        self.added = False
        self.replans = 0

    def now(self):
        return self.s.clock.now() - self.t0

    def drive_leg(self, a, b, mvs):
        for mv in mvs:
            t_start = self.now()
            seg = self.s.drive(mv, cs.code_to_duty(mv.race_code), "return", "race plan")
            self.moves.append(dict(leg="%s>%s" % (a, b), move=mv.label, key=mv.key,
                                   mm=round(mv.mm, 1), speed=mv.race_code,
                                   t_start=round(t_start, 2), time_s=seg["time_s"],
                                   end_source=seg.get("end_source"),
                                   driven_mm=seg.get("distance_driven_mm")))
            print("   %6.1f s  %-10s %s %4.0f mm  %.2f s  end %s"
                  % (self.now(), mv.label, mv.key, mv.mm, seg["time_s"], seg.get("end_source")),
                  flush=True)
        self.at = b

    def touch(self, name):
        self.s.led.flash(cs.LED_ON_S)
        self.s.wait(cs.TOUCH_S)
        pts = self.P["values"].get(name, 0)
        self.collected += pts
        self.trip_max = max(self.trip_max, pts)
        self.trip_mask.add(name)
        self.last_circle = name
        self.touches.append(dict(target=name, points=pts, t=round(self.now(), 2)))
        print("   %6.1f s  TOUCH %-5s +%d  -> %d on this trip (%d banked)"
              % (self.now(), name, pts, self.collected, self.banked), flush=True)
        self.log.put("event", name="touch", target=name, points=pts, collected=self.collected,
                     banked=self.banked, t_race=round(self.now(), 2))

    def bank(self):
        """Back on base: the trip's points count, plus the highest circle of the
        trip, plus the Grand Tour Bonus if every circle was touched."""
        if not self.trip_mask:
            return
        base = self.trip_max
        grand = 0
        if len(self.trip_mask) == len(self.P["values"]) and not self.grand_done:
            grand = cs.GRAND_TOUR_BONUS
            self.grand_done = True
        self.banked += self.collected + base + grand
        self.parts["circles"] += self.collected
        self.parts["base"] += base
        self.parts["grand_tour"] += grand
        print("   %6.1f s  BASE  banked %d circles + %d base%s  -> %d points"
              % (self.now(), self.collected, base, (" + %d GRAND TOUR" % grand) if grand else "",
                 self.banked), flush=True)
        self.log.put("event", name="bank", circles=self.collected, base=base, grand=grand,
                     banked=self.banked, t_race=round(self.now(), 2))
        self.collected, self.trip_max, self.trip_mask = 0, 0, set()

    @property
    def score(self):
        return self.banked

    def fits(self, a, b):
        """Time for a>b, the touch, and b>HOME, against what is left."""
        legs = self.P["legs"]
        need = leg_seconds(legs[(a, b)], self.factor) + cs.TOUCH_S
        need += leg_seconds(legs[(b, "HOME")], self.factor) if b != "HOME" else 0.0
        left = self.race_s - SAFETY_S - self.now()
        return need <= left, need, left

    def extra(self):
        """The rules-based planner from here, at this race's measured pace."""
        legs = self.P["legs"]
        lt = lambda a, b: leg_seconds(legs[(a, b)], self.factor) if (a, b) in legs else None
        start = (self.at, self.last_circle, self.trip_max,
                 sum(1 << k for k, n in enumerate(self.P["values"]) if n in self.trip_mask),
                 self.grand_done, self.banked + self.collected, self.now())
        pl = cs.plan_race(None, self.P["values"], lt, race_s=self.race_s, start=start)
        seq = pl["sequence"]
        if seq:
            gain = pl["score"] - self.expected_if_home_now()
            print("   %6.1f s  spare time (pace x%.2f): adding %s  -> +%d points, home ~%.0f s"
                  % (self.now(), self.factor, " > ".join(seq), gain, pl["home_s"]), flush=True)
            self.log.put("event", name="extra", seq=seq, gain=gain, factor=round(self.factor, 3),
                         t=round(self.now(), 2))
            self.replans += 1
        return seq

    def expected_if_home_now(self):
        g = (cs.GRAND_TOUR_BONUS if len(self.trip_mask) == len(self.P["values"])
             and not self.grand_done else 0)
        return self.banked + self.collected + (self.trip_max if self.trip_mask else 0) + g

    def learn(self, mvs, t_before):
        """Keep the speed factor honest: if the race is running slower than the
        survey said, use that for the remaining decisions."""
        model = leg_seconds(mvs, 1.0)
        if model > 1.0:
            real = self.now() - t_before
            f = 0.5 * self.factor + 0.5 * real / model
            self.factor = min(1.5, max(0.7, f))

    def run(self):
        """Follow the accepted plan. Before each circle check it still fits with
        the trip home (else go home now). When the plan is done, look for spare
        time: if this race is running faster than the survey said, add circles on
        the way home (e.g. T_2, T_1). --no-replan: never add."""
        route = self.P["route"]
        legs = self.P["legs"]
        self.s.space.start()
        self.t0 = self.s.clock.now()
        self.s.t_start = self.t0
        try:
            todo = [b for _, b, _ in route][:-1]          # final HOME is implied
            while True:
                while todo:
                    b = todo[0]
                    if b == "HOME":
                        mvs = legs[(self.at, "HOME")]
                        self.drive_leg(self.at, "HOME", mvs)
                        self.bank()
                        self.s.wait(cs.HOME_PAUSE_S)
                        todo = todo[1:]
                        continue
                    ok, need, left = self.fits(self.at, b)
                    if not ok:
                        print("   %6.1f s  %s would need %.1f s, %.1f s left — going HOME"
                              % (self.now(), b, need, left), flush=True)
                        self.msgs.add("RACE_SHORT", "WARN", "skipped %s and the rest of the plan "
                                      "(needed %.1f s, %.1f s left)" % (b, need, left))
                        self.went_home_early = True
                        todo = []
                        break
                    t_before = self.now()
                    mvs = legs[(self.at, b)]
                    self.drive_leg(self.at, b, mvs)
                    self.learn(mvs, t_before)
                    self.touch(b)
                    todo = todo[1:]
                # plan done: is there spare time for more?
                if not self.replan_on or self.added:
                    break
                self.added = True
                more = self.extra()
                if not more:
                    break
                todo = more
            if self.at != "HOME":
                self.drive_leg(self.at, "HOME", legs[(self.at, "HOME")])
            self.bank()
            self.finish_t = self.now()
            self.finish_blink()
        except cs.OperatorStop:
            self.s.r.set_twist(0.0, 0.0, 0.0)
            self.end_reason = "operator stop"
            self.finish_t = self.now()
        except cs.StopRun as e:
            self.s.r.set_twist(0.0, 0.0, 0.0)
            self.end_reason = "stopped: %s" % e
            self.finish_t = self.now()
        finally:
            self.s.r.set_twist(0.0, 0.0, 0.0)
            self.s.led.off()            # never leave the LED on, however the race ends
            self.s.space.stop()
        return self.end_reason

    def finish_blink(self):
        """Home and banked: blink fast for FINISH_LED_S, then off. Blocking, and
        deliberately not self.s.wait(): the race is already over, so a stop
        signal now must not turn a finished race into an 'operator stop'."""
        led, clk = self.s.led, self.s.clock
        half = 0.5 / FINISH_BLINK_HZ
        t_end = clk.now() + FINISH_LED_S
        on = True
        try:
            while clk.now() < t_end:
                led._set(on)
                on = not on
                clk.sleep(half)
        finally:
            led.off()


# ----------------------------------------------------------------------------
# main
# ----------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plan", default=None, help="race_plan.json (default: newest)")
    ap.add_argument("--map", default=cs.MAP_DEFAULT)
    ap.add_argument("--walls", default=cs.WALLS_DEFAULT)
    ap.add_argument("--geometry", default=cs.GEOMETRY_FILE)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--yes", action="store_true", help="start without waiting for Enter")
    ap.add_argument("--race-s", type=float, default=cs.RACE_S, help="race length, s")
    ap.add_argument("--no-wall-end", action="store_true")
    ap.add_argument("--no-side-hold", action="store_true")
    ap.add_argument("--start", choices=("enter", "jsumo"), default="enter",
                    help="how the race starts: Enter key, or the JSumo module on GPIO %d"
                         % START_PIN_BCM)
    ap.add_argument("--start-pin", type=int, default=START_PIN_BCM, help="BCM pin for --start jsumo")
    ap.add_argument("--no-replan", action="store_true",
                    help="follow the accepted plan exactly (only the go-home-early check)")
    ap.add_argument("--data-dir", default=cs.DATA_DIR_DEFAULT)
    args = ap.parse_args()
    cs.load_geometry(args.geometry)

    print("=" * 76)
    print("  race_runner.py   [%s]" % RACE_VERSION)
    print("=" * 76)
    plan_path = args.plan or newest_plan(args.data_dir)
    if not plan_path or not os.path.exists(plan_path):
        print("  No race_plan.json found — run circle_survey.py and accept a plan first.")
        return 2
    print("  PLAN  %s  (saved %s)" % (plan_path, time.strftime(
        "%d %b %H:%M", time.localtime(os.path.getmtime(plan_path)))))
    print("  MAP   %s\n  WALLS %s\n  ROBOT %s" % (args.map, args.walls, cs.GEOMETRY_SOURCE))

    msgs = cs.Messages()
    smap = cs.SurveyMap(args.map, msgs)
    walls = cs.Walls(args.walls, msgs)
    if msgs.refusals():
        print("\n  Map refused — fix it and run again.")
        return 2
    graph = cs.Graph(smap)
    P = load_plan(plan_path, smap, graph, msgs)
    if P is None or msgs.refusals():
        print("\n  Plan refused.")
        return 2
    factor, why = speed_factor(plan_path)
    pl = P["plan"]["plan"]
    # match the planner's own estimate (it used the measured move times)
    model = sum(leg_seconds(mvs, 1.0) for _, _, mvs in P["route"])
    n_touch = sum(1 for _, b, _ in P["route"] if b != "HOME")
    if model > 0 and pl.get("home_s"):
        f_plan = (pl["home_s"] - n_touch * cs.TOUCH_S) / model
        if f_plan > factor:
            factor, why = f_plan, why + "; planner's measured times -> x%.2f" % f_plan

    print("\n  RACE PLAN: %s" % " > ".join(P["plan"]["sequence"]))
    bd = cs.score_breakdown([n for n in P["plan"]["sequence"][1:-1]], P["values"])
    print("  scores (rules): %d circles + %d base + %d grand tour = %d points; survey said home at %.1f s"
          % (bd["circles"], bd["base"], bd["grand_tour"], bd["total"], pl["home_s"]))
    print("  timing: %s" % why)
    total = 0.0
    for a, b, mvs in P["route"]:
        t = leg_seconds(mvs, factor) + (cs.TOUCH_S if b != "HOME" else 0.0)
        total += t
        print("   %-5s > %-5s %s   ~%.1f s (cum %.1f)" % (
            a, b, "  ".join("%s %s%.1f@%s" % (m.label, m.key, m.mm / cs.IN, m.race_code)
                            for m in mvs), t, total))
    if args.dry_run:
        print("\n  Dry run — nothing moved.")
        return 0

    # ------------------------------------------------------------ hardware
    stamp = time.strftime("%Y%m%d_%H%M%S")
    outdir = os.path.join(args.data_dir, "race_%s" % stamp)
    os.makedirs(outdir, exist_ok=True)
    log = cs.SniffLogger.make(os.path.join(outdir, "log.jsonl"))
    msgs.log = log
    log.put("event", name="race_begin", version=RACE_VERSION, plan=plan_path,
            sequence=P["plan"]["sequence"], factor=factor)
    robot = None
    rc = 1
    try:
        print("\n  PREFLIGHT")
        if args.sim:
            import survey_sim
            robot = survey_sim.SimRobot(
                walls, smap.home,
                geom=dict(half_w=cs.HALF_W, front=cs.BODY_FRONT, rear=cs.BODY_REAR,
                          tof_side=cs.TOF_SIDE_OFF, tof_side_fwd=cs.TOF_SIDE_FWD,
                          tof_rear=cs.TOF_REAR_OFF, lidar_fwd=cs.LIDAR_FWD_OFF,
                          tof_bias=cs.TOF_BIAS, lidar_bias=cs.LIDAR_BIAS))
        else:
            robot = cs.RealRobot(log, msgs)
        cs.correct_sensors(robot)
        msgs.clock = robot.clock
        if msgs.refusals():
            print("\n  Refused at preflight — see above.")
            return 2
        import heading_hold as hh_mod
        survey = cs.Survey(robot, smap, walls, args, msgs, log, outdir, stamp)
        if robot.sim:
            robot.attach_survey(survey)
        survey.preflight_drift = cs.hardware_preflight(robot, survey, msgs, robot.clock)
        cs.lidar_handedness(survey, msgs)
        if msgs.refusals():
            print("\n  Refused at preflight — see above.")
            return 2
        survey.imu = cs.DriftImu(robot.imu_dev, robot.clock)
        try:
            survey.hh = hh_mod.HeadingHold(survey.imu)
        except hh_mod.NotCalibrated as e:
            print("  heading hold not calibrated: %s" % e)
            return 2
        survey.imu.reset_heading()
        if abs(survey.preflight_drift or 0.0) < 0.2:
            survey.imu.set_rate(survey.preflight_drift or 0.0)
        robot.clock.sleep(0.1)
        survey.hh.set_target(0.0)
        rear_in, left_in = cs.home_placement(smap.home)
        print("\n  HOME placement: rear face %.2f in from the south wall, left ToF face %.2f in "
              "from the west wall" % (rear_in, left_in))
        snap = survey.snapshot("HOME", smap.home, "home")
        for ax in ("x", "y"):
            e = snap["err_%s_mm" % ax]
            if e is not None and abs(e) > cs.HOME_REFUSE_MM:
                msgs.add("HOME_OFF", "REFUSE", "%s off by %+.0f mm at home" % (ax.upper(), e))
            elif e is not None and abs(e) > cs.HOME_WARN_MM:
                msgs.add("HOME_OFF", "WARN", "%s off by %+.0f mm at home" % (ax.upper(), e))
        if msgs.refusals():
            print("\n  Move the robot to HOME and run again.")
            return 2

        # ------------------------------------------------------------ start
        print("\n  READY — %d points planned. SPACE BAR stops the robot." % bd["total"])
        switch = None
        if args.start == "jsumo" and not args.sim:
            switch = StartSwitch(args.start_pin)
            switch.wait_start()
        elif not args.yes and sys.stdin.isatty():
            input("  Press Enter to START the race ")
        race = Race(survey, P, factor, msgs, log, race_s=args.race_s)
        if switch:
            switch.watch_stop(survey)
        race.replan_on = not args.no_replan
        print("\n  GO", flush=True)
        reason = race.run()
        if switch:
            switch.done = True

        # ------------------------------------------------------------ result
        home = race.at == "HOME" and race.end_reason == "complete"
        in_time = home and race.finish_t <= args.race_s
        print("\n  RACE ENDED: %s" % reason)
        print("  touches : %s" % (" > ".join(t["target"] for t in race.touches) or "-"))
        print("  score   : %d points  (%d circles + %d base + %d grand tour)%s"
              % (race.score, race.parts["circles"], race.parts["base"], race.parts["grand_tour"],
                 "" if in_time else
                                            "  (NOT home in time — check the rules)"))
        print("  time    : %.1f s of %.0f  (survey predicted %.1f)"
              % (race.finish_t, args.race_s, pl["home_s"]))
        if race.went_home_early:
            print("  went home early to stay inside the time")
        out = dict(version=RACE_VERSION, stamp=stamp, plan_file=plan_path,
                   planned=P["plan"]["sequence"], planned_score=pl["score"],
                   predicted_home_s=pl["home_s"], factor_start=factor, factor_end=race.factor,
                   end_reason=reason, home=home, in_time=in_time, finish_s=round(race.finish_t, 2),
                   score=race.score, score_parts=race.parts, touches=race.touches, moves=race.moves,
                   went_home_early=race.went_home_early, replans=race.replans,
                   factor_used=race.factor, messages=msgs.items)
        with open(os.path.join(outdir, "race.json"), "w") as fh:
            json.dump(out, fh, indent=1)
        print("  saved   : %s" % os.path.join(outdir, "race.json"))
        if robot.sim:
            robot.report()
        rc = 0 if in_time else 1
    finally:
        if robot:
            try:
                robot.set_twist(0.0, 0.0, 0.0)
            except Exception:
                pass
            robot.close()
        log.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())
