# Oct 24 competition — aruco_finder

Run everything from this folder with the venv active:

    cd ~/aruco_finder/"oct24 competition"
    source ../venv/bin/activate

The drivers (run1_speed_sweep_v5, heading_hold, track_hold, imu, tof, lidar) and the
calibration files (heading_cal.json, imu_bias.json) are shared from ~/aruco_finder.
Data goes to ~/aruco_data/oct24/.

## Files here

| file | what |
|---|---|
| circle_survey.py | survey + race plan (circle-survey-v10-oct24) |
| race_runner.py | the race (race-runner-v4-oct24) |
| encoder_check.py | wheel check (`--hand`, block, `--floor`) |
| survey_sim.py | desk simulator |
| survey_map_v2.ods | competition map, moves corrected to the point table (see below) |
| competition_walls_oct24.json | walls from Circle_Touch_table competition Oct 24.stl |
| robot_geometry.json | sensor positions / corrections (same as the test table) |

## Competition day

    python3 encoder_check.py --floor                     # wheels OK?
    python3 circle_survey.py --dry-run --fwd 8 --strafe 8 # map + walls + speeds
    python3 circle_survey.py --fwd 8 --strafe 8           # the survey -> [a]ccept
    python3 race_runner.py --dry-run                      # right plan, timing
    python3 race_runner.py --start jsumo                  # the race (JSumo on GPIO 24 / pin 18)

Home placement: rear face 3.0 in from the south wall, left ToF face 4.5 in from the west wall.

## What changed for Oct 24

- Walls from the STL: table 48 x 96; the X=35 wall north of the y=35 wall now runs to y 49
  (was 42); stub at X 28.5, y 91-96; long wall X=14 to y 84. Wall thickness kept at 0.5 in
  (the STL draws ~0.34 in).
- Circles in the STL: home (7,7), T_1 (42,7), T_2 (7,28), T_3 (7,42), T_4 (42,70).
- survey_map_v2.ods corrected so the moves land on the point table: D y 55 -> 56 (C>D 28),
  F x 27 -> 28 (F>T_3 21), I>J 24 -> 26 (J at y 90). Least wall clearance on the route 32 mm
  (L>M passing the X=35 wall). Your original is unchanged in ~/aruco_finder.
- Strafe allowed up to 8 (warning above 6). Strafe 8 has NOT been run on the robot yet —
  run one survey at --fwd 8 --strafe 8 on the test table first (with ../survey_map_v1.ods and
  ../test_table_walls.json) and check SLIDE warnings and the return rows' end errors.
- Strafe counts/mm (9.45) were measured on the test table; the competition surface may differ.
  Moves that end on the LiDAR wall reading are not affected; the rest are.

## Simulator, 13 Oct (fwd 8 / strafe 8, competition walls)

Survey complete 166 s, plan 47 (37 circles + 10 base); race: T_2 T_3 T_4 T_3 T_4 T_3, then
spare time added T_2 > T_1 -> 53 points (40 + 10 base + 3 grand tour), home 144.6 s.
