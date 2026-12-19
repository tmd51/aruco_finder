# Circle touch — survey script plan (REVIEWED — ready for code)

**6–8 Oct 2026, eighteen review passes.** Review of Tom's `survey_map_v1.ods` and the
agreed shape of the survey script. **No code written yet. Tom confirmed the plan on 8 Oct
("everything else looks good"); code starts on his go-ahead.** The pre-race system check
(§9) is a separate, later piece.

> **Correction (pass 7).** Earlier passes said the gap between the long wall's end near J
> and the stub was 169 mm and called the K→L drop the hardest move on the course.
> **That was wrong** — it came from the stub's position in `maze_reference_4.png`. Tom
> measured it: **355 mm**. The corner is ordinary and v1's K at X = 22 was right.
> That image also has the along-table walls 1 in off (13/20/34 instead of 14/21/35) and a
> wall section of 8.6 mm instead of 0.5 in. **Do not rebuild walls from that image.**

## 1. What the script does

Drives the survey map, stops at each target and collects data from all sensors, returns
home, computes the best scoring path, displays it with a per-segment speed report, then
asks **accept / new survey map**. On accept it holds and waits for the racing command.
JSumo start comes later. No rotations in this event.

## 2. Settled with Tom

- **Script flow in §7 is agreed**, all eight steps.
- **`survey_map_v1` is for the TEST table: 46.6 × 93 in inside** — 3 in shorter and 1.4 in
  narrower than competition (48 × 96).
- **Walls are on 7 in centres measured from the home corner, and 0.5 in thick.** Only the
  cells at the far sides are short.
- **Tom will write `survey_map_v2` on competition day, changing only two moves: I→J and
  M→T4.**
- **`survey_map_v1` updated by Tom (8 Oct): I→J 24, M→T4 12.5.**
- **K→L stays at 4 in.**
- **Stub at X = 28, 5 in long, on both tables (8 Oct).** Competition y 91–96; test table
  y 88–93. Tom is cutting the test stub from 6 in to 5 in so the test corner matches
  competition (a 6 in stub left only ±11.5 mm on L→M).
- **Long wall's end near J**: y = 84 in competition; Tom is setting the test table to
  match (y = 81, i.e. 12 in from the far wall; it was 80.5).
- **T2 is at y = 28.**
- **Table is North–South: North at the T4 end, home at the South end.** The robot faces
  North for the whole run, so W = North and D = East.
- **Survey limit is 4 minutes; one survey run per competition period.**
- **Return home by reversing the moves.**
- **Separate forward and strafe speeds.**
- **Survey (outbound) speed is a constant 0.35, forward and strafe (8 Oct).** Chosen for
  accuracy: at 0.35 all four wheels run within ~2 %, the forward low-speed curve is gone,
  and strafe slide is a few mm per leg even without correction. Column C is not used.
- **Race speeds (return trip), confirmed 8 Oct:**
  - **Test runs: one forward and one strafe speed per run**, on the command line or at a
    prompt (§3). They apply to every row on the return.
  - **Competition: column D of the survey map, per row**, filled in from the test runs.
  - First trials: forward 6, 7, 8; strafe 5.
- **Target stops are decided by the robot (8 Oct).** Settle ~0.3–0.4 s, then keep
  collecting until the last three LiDAR medians agree within a few mm; ceiling 2 s.
  Expected ~1 s. The first record-only test run keeps 5 s so the log shows how fast the
  readings settle.
- **Target signal, survey AND race (8 Oct):** at each circle the robot pauses **~1 s**,
  the **LED comes on as the pause begins and stays on for 5 s** while the robot drives on
  (timer, not a wait), and the **change of direction** leaving the circle is the second
  confirmation. To be confirmed after testing. Planner touch cost = 1 s.
- **Record-only on the first run**, correction switched on after.
- **Race speed: Tom is open to anything up to 100 % if the robot handles it.**
- **On competition day several robots share the table for their surveys, and this robot
  can be removed from the table at any time.**
- **Message catalogue in §11 confirmed (8 Oct).**
- **Per-segment speed report after every run (8 Oct)** — §12. Tom needs it to choose
  column D row by row.
- **Pre-race system check wanted** — sensors and Pico verified before the race. Later
  (§9).

## 3. How the sheet reads

Columns A–F are the program; H onward is Tom's working (leg label, inches, point table).

| col | meaning |
|---|---|
| A | move key: **W** forward (+Y, North), **S** reverse, **A** strafe left, **D** strafe right (+X, East), **X** stop at a target |
| B | distance, mm (= inches × 25.4). A zero-length row is skipped and same-direction neighbours join into one move |
| C | not used — survey speed is fixed at 0.35 |
| D | **racing speed** for that move, tens of percent duty (7 = 70 %); used when no per-run speeds are given |
| E | not used — target stops end when the readings are steady (§2) |
| F | target value at an X row |

### How a run gets its speeds (confirmed 8 Oct)

- **Per-run speeds on the command line**, e.g. `--fwd 7 --strafe 5`. If they are left
  off, the script **asks at the start**, showing column D's values as the default — press
  Enter to use the sheet. The values used go into the log, the result screen and the
  segment report.
- **A speed is a ceiling.** Each move ramps up and down; a short move may never reach it.
- **Reversed moves use the speed of the row they reverse** when column D is in use. A
  stretch of floor driven by two rows (e.g. A–T1) uses the row going the same direction.
- **Every speed is checked before the robot moves** (§11): warn above forward 8.5 /
  strafe 5; refuse above forward 9 / strafe 7 (fastest ever tested) or below forward 0.7 /
  strafe 1.5 (robot won't move).

Frame: origin at the home corner, X across the width, Y along the length, robot long axis
along Y. **Not the 18 Sep convention (+x North, +y East)** — convert once on load.

The route is a tree with stubs at A (T1), B (T2) and G (T3), so every target-to-target
path comes from reversing moves. Values 1 / 2 / 5 / 10.

## 4. Test-table walls (centre lines, inches from the home corner, 0.5 in thick)

| wall | from | to |
|---|---|---|
| y = 14 | (35, 14) | east wall |
| y = 21 | west wall | (21, 21) |
| y = 35 | west wall | (35, 35) |
| y = 56 | west wall | (7, 56) |
| y = 63 | (21, 63) | east wall |
| y = 70 | (14, 70) | (21, 70) |
| X = 14, long wall near J | (14, 70) | (14, 81) |
| X = 21 | (21, 49) | (21, 70) |
| stub | (28, 88) | far wall (28, 93) |
| X = 35 | (35, 14) | (35, 21) |
| X = 35 | (35, 35) | (35, 42) |
| X = 35, beside T4 | (35, 63) | (35, 77) |

Competition differs only in: table 48 × 96, long wall's end at (14, 84), stub
(28, 91)–(28, 96), east-side walls running to X = 48.

**Current map: `~/aruco_finder/test_table_map_2026-10-08.png`.** The 2026-10-06 file
there has the stub at 27.1 and is superseded.

## 5. Route and moves on the test table

Home (7,7) → T1 (40,7) → A (28,7) → B (28,28) → T2 (7,28) → C (40,28) → D (40,56) →
E (28,56) → F (28,42) → T3 (7,42) → G (12,42) → H (12,62.5) → I (7,62.5) → J (7,86.5) →
K (22,86.5) → L (22,82.5) → M (40,82.5) → T4 (40,70).

| leg | key | in | least room to a wall, mm |
|---|---|---|---|
| Home→T1 | D | 33 | 62 |
| T1→A | A | 12 | 62 |
| A→B | W | 21 | 62 |
| B→T2 | A | 21 | 62 |
| T2→C | D | 33 | 62 |
| C→D | W | 28 | 46 |
| D→E | A | 12 | 62 |
| E→F | S | 14 | 62 |
| F→T3 | A | 21 | 62 |
| T3→G | D | 5 | 62 |
| G→H | W | 20.5 | 46 |
| H→I | A | 5 | 50 |
| **I→J** | W | **24** (competition 27) | 50 |
| J→K | D | 15 | **24** above the long wall's end |
| K→L | S | 4 | 56 |
| L→M | D | 18 | **24** under the stub, **24** above the wall beside T4 |
| **M→T4** | S | **12.5** (competition 15.5) | 46 |

7595 mm out. Robot 150 × 218 mm, long axis along Y. At K the robot has about 120 mm to the
long wall and 71 mm to the stub. In competition the same moves (I→J 27, M→T4 15.5) give
24 mm above the wall end, 24 mm under the stub and 100 mm above the wall beside T4.

## 6. Speed limits from the measured data

- **Forward: ~0.85 practical top.** Above that the firmware's wheel budget
  (|vx| + |vy| + |ω| ≤ 1) leaves nothing for heading correction. Measured to 0.90
  (311 mm/s); heading hold tested to 0.70.
- **Strafe: accurate to 0.50.** At 0.70, 36–49 mm mid-leg sway — more than the 24 mm tight
  spots, close to the 46–62 mm corridor room. Strafe above 0.70 never measured; 59 % of
  the route is strafe.
- **Dead band:** forward ~0.066, strafe breakaway ~0.15.
- **Acceleration is the biggest unknown** and matters as much as top speed, because many
  legs are short. The segment report (§12) measures it on every run.

Race preview, test-table distances (gentle 300 / harder 600 mm/s² ramp; 1.5 s touch):

| forward / strafe | Home→T4 | race preview |
|---|---|---|
| 0.35 / 0.35 | 66–68 s | 15 / 20 |
| 0.55 / 0.50 | 44–48 s | 26 / 35 |
| 0.85 / 0.50 | 39–44 s | 35 / 38 |
| 0.85 / 0.70 | 33–39 s | 39 / 45 |
| 1.0 / 1.0 (strafe unmeasured) | 29–36 s | 41 / 54 |

## 7. Agreed script flow

1. **Load and check the map before moving.** Read the .ods directly (stdlib zip + XML).
   Rebuild coordinates from the moves, compare with the point table, check every leg's
   swept body against the wall file for that table, take the run's race speeds (§3) and
   check them, print the route with total distance and predicted time. Refuse a map that
   fails. **Compute a fallback plan from the sheet alone here.**
2. **Preflight.** Firmware ID is v8, odom fresh, gyro bias, ToF and LiDAR alive, and a wall
   snapshot at home. (The fuller pre-race system check in §9 is separate.)
3. **Drive out at 0.35**, one absolute heading held throughout. W/S end on encoder
   distance; A/D end on lateral distance with rear-ToF track hold where a wall is behind.
   Ramp up and down on every leg, starting from breakaway duty.
4. **At every stop** a short wall snapshot; **at every X**: stop, settle, **LED on as the
   measurement starts**, full snapshot ending when steady (~1 s, 2 s ceiling), then drive
   on with the **LED staying lit until 5 s after it came on** (LED on Pi 5 BCM GPIO 25).
   **Write the log to disk after every stop.**
5. **Return home at the run's race speeds**, reversing the moves and skipping the stubs.
   T4→home is the longest drive the race makes, so its leg times are measured, not
   modelled. Closing error at home says whether the map held.
6. **Plan** from the measured leg times with a 1 s touch at each circle; DP from the
   18 Sep plan, 150 s.
7. **Display** the as-driven map, the error at each stop, chosen sequence, expected score,
   time home and margin, a ±15 % sensitivity line, the speeds used, every message from
   §11 with counts, and **the per-segment speed report (§12)**.
8. **Ask: accept / new survey map / quit.** Accept writes `race_plan.json` and holds.

Expected time: out ~95 s + back at race speed ~40 s + corner stops ~15 s ≈ **150 s**,
about 90 s inside the 4 minutes.

LED overlap: targets are at least ~9 s apart at survey speeds, so a 5 s LED never runs into
the next target. If it ever did (fast race shuttling), blank it ~0.3 s and relight so each
touch reads as a separate flash.

### The robot can be taken off the table at any moment

- **An operator stop at any point** (key over SSH) halts the motors and goes straight to
  step 6 with whatever was recorded. The log is written after every stop.
- **Robot not home is fine** — it can be carried off.
- **Missing return trip** → race-speed times fall back to the scaling calibrated on the
  test table.
- **Missing targets** → those targets fall back to the sheet's positions and modelled
  times, and the display says which numbers are measured and which are not. The segment
  report covers whatever was driven.

## 8. Test-table programme (practice, no time limit)

1. Record-only run, 5 s target stops; repeat to see run-to-run spread.
2. Correction on, adaptive target stops.
3. **Race-speed ladder on the return: strafe 5, forward 6, then 7, then 8**, chosen per run
   (`--fwd 6 --strafe 5`, …).
4. Compare runs segment by segment in `segments_all.csv` (§12); fill column D row by row
   with the fastest value each segment handled cleanly.
5. Rehearse a full competition-style survey using column D, including an operator stop
   part-way, to check the fallback paths.
6. Watch the touch signal from where a referee would stand.

## 9. Still open

1. Tom to cut the stub to 5 in and set the long wall's end at 81 on the test table.
2. **Pre-race system check** — design before finishing: sensors (LiDAR, three ToF, IMU),
   Pico link and firmware ID, encoders, LED. Many of the preflight checks in §11 carry
   over.
3. Confirm the touch signal after testing, and ideally with the referees beforehand.

## 10. Things the existing code does not have

- **`square_test.py` has no acceleration ramp**, and neither does the v8 firmware.
- `drive_leg` and `strafe_leg` **zero the heading at the start of every leg**. A 31-leg
  out-and-back needs one absolute heading (North) held from the start.
- `strafe_leg` ends on a left-ToF band, not on a distance. A map-driven strafe needs a
  distance stop (lateral counts, 10.39 /mm, ±2.5 %) with a wall check at the end.
- No snapshot routine, no map loader, no planner, no display, no operator stop path, no
  system check, no non-blocking LED timer, no message catalogue, no segment report.

## 11. Messages during the test phase (confirmed 8 Oct)

Three levels. **REFUSE** — before moving; the robot doesn't start. **STOP** — motors stop
at once, the run goes straight to planning with what it has. **WARN** — the run carries
on. Every message is printed live with its code, plain wording, where it happened (leg or
stop), the numbers behind it and what the robot did; all are logged, summarised on the
result screen, and attached to their segment in the segment report. **Thresholds are first
guesses, tuned from the first runs.**

**Before moving — the map and speeds**

| code | level | meaning |
|---|---|---|
| MAP_READ | REFUSE | file can't be opened, or columns A–F missing |
| MAP_ROW | REFUSE | unknown move key, or a missing/negative distance (row number given) |
| MAP_POINT | WARN | the moves don't land on the point table (both values shown) |
| MAP_WALL | REFUSE | a move's swept body hits a wall in the wall file (leg, wall, mm) |
| MAP_TIGHT | WARN | a move passes within 15 mm of a wall |
| SPEED_HIGH | WARN / REFUSE | above forward 8.5 / strafe 5; refuse above 9 / 7 |
| SPEED_LOW | REFUSE | below forward 0.7 / strafe 1.5 |
| TIME_BUDGET | WARN | predicted survey time leaves under 30 s of the 4 minutes |

**Preflight — the hardware**

| code | level | meaning |
|---|---|---|
| PICO_MISSING | REFUSE | no Pico on /dev/ttyACM0 |
| PICO_REPL | REFUSE | Pico sitting at the REPL (main.py stopped); one soft reboot is tried first |
| FIRMWARE | REFUSE | FIRMWARE_ID isn't the v8 build |
| ODOM_STALE | REFUSE | no odometry from the Pico |
| IMU_NONE / IMU_MOVING | REFUSE | no IMU data, or the robot moved during the gyro-drift measurement |
| IMU_DRIFT | WARN | gyro drift still high after correction |
| LIDAR_NONE | REFUSE | no scans from the LiDAR |
| LIDAR_SPARSE | WARN | scans with few points — check for sunlight on the table |
| TOF_NONE | REFUSE | a ToF sensor isn't answering (which one) |
| HOME_OFF | WARN / REFUSE | walls at home don't match where the map puts the robot (warn 15 mm, refuse 40 mm) |
| LOG_WRITE | REFUSE | log file can't be written, or a test write doesn't read back |

**While driving**

| code | level | meaning |
|---|---|---|
| ODOM_LOST | STOP | no odometry for 0.5 s |
| SENSOR_LOST | STOP / WARN | ToF or LiDAR stopped reporting — STOP if the move depends on it |
| WRONG_WAY | STOP | robot moving opposite to the command for 0.5 s (a sign error) |
| WALL_CLOSE | STOP | a sensor reads a wall closer than 15 mm in the direction of travel |
| HEADING_DRIFT | WARN / STOP | heading off by more than 2° (warn), 5° or still growing (stop) |
| SLIDE | WARN / STOP | sideways slide during a strafe beyond 20 mm (warn) / 40 mm (stop) |
| MOVE_TIMEOUT | STOP | a move takes more than twice its predicted time |
| WHEEL_BUDGET | WARN | speed plus corrections exceed what the motors can give, so the Pico scales every wheel down |
| WHEEL_MISMATCH | WARN | one wheel more than 10 % off the others (binding roller, loose hub) |
| OPERATOR_STOP | — | stop key pressed; logged, not an error |

**At a stop**

| code | level | meaning |
|---|---|---|
| NOT_STEADY | WARN | readings didn't settle within 2 s; the best available are used |
| POSITION_OFF | WARN / STOP | walls say the robot is off its waypoint by > 15 mm (warn), > 40 mm (stop when correction is on; record-only just reports) |
| HEADING_OFF | WARN | heading more than 1.5° off North at a stop |

**After the run**

| code | level | meaning |
|---|---|---|
| HOME_CLOSE | WARN | closing error at home over 25 mm |
| PLAN_FALLBACK | WARN | some legs or targets weren't measured; sheet values used (listed) |
| T4_OUT_OF_REACH | WARN | T4 doesn't fit in 150 s at these race speeds |
| LOG_SAVE | WARN | final log or `race_plan.json` didn't save — shown before the accept prompt |

## 12. Per-segment speed report (Tom, 8 Oct)

After every run, one row per segment driven, outbound and return. Printed on screen and
written as `segments_<run>.csv` beside the log; each run's rows are also appended to
`segments_all.csv` so runs can be compared side by side. CSV opens in LibreOffice Calc.

| column | what it is |
|---|---|
| run, time | run id and start time |
| phase | out (0.35) or return (race) |
| segment | e.g. `J>K`; joined moves listed as one |
| key, axis | W/S/A/D; forward or strafe |
| commanded speed | duty used, and where it came from (fixed 0.35 / command line / column D) |
| distance planned | from the sheet, mm |
| distance driven | encoder (lateral counts for strafes), mm |
| distance by walls | from the stop snapshot where a wall is in range, mm |
| time | start of ramp to standstill, s |
| average speed | distance / time, mm/s |
| peak speed | highest measured, mm/s; and whether the commanded speed was reached |
| time to peak | how long the ramp-up took, s |
| acceleration | measured up and down, mm/s² |
| coast | travel after the motors cut, mm |
| end error | along-track and sideways at the stop, by walls, mm |
| slide | sideways drift during a strafe (rear ToF), mm, max and end |
| heading | max and end error, ° |
| closest wall | least clearance seen during the segment, mm |
| messages | any §11 codes raised on that segment |

The return rows are what column D is chosen from: for each segment, the fastest run whose
end error, slide and closest-wall figures stayed clean. Short segments will show the
commanded speed not being reached — that is expected, and is why the speed is a ceiling.
