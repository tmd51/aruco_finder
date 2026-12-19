#!/usr/bin/env bash
# setup_ros2_v2.sh (19 Dec 2026) - build and check the aruco packages
# Safe to run again. Does not move the robot or open any hardware.
set -o pipefail
WS="$HOME/ros2_ws"; VENV="$HOME/aruco_finder/venv/lib/python3.12/site-packages"; LIBS="$WS/python_libs"
OUT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/setup_ros2_$(date +%Y%m%d_%H%M%S).txt"
clean() { env -i HOME="$HOME" USER="${USER:-}" TERM="${TERM:-xterm}" LANG="${LANG:-C.UTF-8}" \
  PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin WS="$WS" LIBS="$LIBS" bash --noprofile --norc -c "$1"; }
main() {
  echo "[1/4] sensor libraries: copying the ones you already use from the aruco_finder venv"
  [ -d "$VENV" ] || { echo "  STOPPED: $VENV not found"; return 1; }
  rm -rf "$LIBS.new"; mkdir -p "$LIBS.new" || return 1
  touch "$LIBS.new/COLCON_IGNORE"
  local f n
  for f in "$VENV"/*; do
    n="$(basename "$f")"
    case "$n" in                  # numpy, cv2 and matplotlib stay out: ROS uses the system ones
      adafruit*|Adafruit*|analogio.py|binho*|bitbangio.py|board*|busio.py|circuitpython_typing|digitalio.py|\
      keypad.py|lgpio*|_lgpio*|microcontroller*|micropython*|neopixel_write.py|onewireio.py|pulseio.py|pwmio.py|\
      pyftdi*|rainbowio.py|sysv_ipc*|typing_extensions*|usb|usb_hid.py|pyusb*) cp -r "$f" "$LIBS.new/" || return 1;;
    esac
  done
  rm -rf "$LIBS" && mv "$LIBS.new" "$LIBS" || return 1
  echo "  $(ls "$LIBS" | wc -l) items in ~/ros2_ws/python_libs"
  echo; echo "[2/4] build"
  clean 'source /opt/ros/jazzy/setup.bash && cd "$WS" && colcon build --symlink-install' || { echo "  STOPPED: build failed"; return 1; }
  echo; echo "[3/4] code tests (no robot needed)"
  clean 'python3 -c "import pytest" 2>/dev/null || { echo "  skipped, pytest is not installed"; exit 0; }
    for p in aruco_bringup aruco_nav; do (cd "$WS/src/$p" && python3 -m pytest -q -p no:cacheprovider test) || exit 1; done' || return 1
  echo; echo "[4/4] checks"
  clean 'source /opt/ros/jazzy/setup.bash && source "$WS/install/local_setup.bash"; f=0
    ok() { echo "  ok   $1"; }; bad() { echo "  BAD  $1"; f=1; }
    for n in pico_node lidar_node sensors_node odometry_node; do
      ros2 pkg executables aruco_bringup | grep -q " $n\$" && ok "$n installed" || bad "$n not installed"; done
    for m in pico_node lidar_node odometry_node; do
      e=$(python3 -c "import aruco_bringup.$m" 2>&1) && ok "$m loads" || bad "$m: $(tail -1 <<<"$e")"; done
    e=$(PYTHONPATH="$LIBS:$PYTHONPATH" python3 -c "import aruco_bringup.sensors_node" 2>&1) && ok "sensors_node loads" || bad "sensors_node: $(tail -1 <<<"$e")"
    e=$(xacro "$WS/src/aruco_mecanum_description/urdf/aruco_mecanum.urdf.xacro" 2>&1 >/tmp/aruco_check.urdf) && ok "robot model loads" || bad "robot model: $(tail -1 <<<"$e")"
    ros2 pkg executables aruco_nav | grep -q " localiser_node\$" && ok "localiser_node installed" || bad "localiser_node not installed"
    e=$(python3 -c "import aruco_nav.localiser_node" 2>&1) && ok "localiser_node loads" || bad "localiser_node: $(tail -1 <<<"$e")"
    for l in "aruco_bringup bringup" "aruco_nav mapping"; do
      e=$(ros2 launch ${l% *} ${l#* }.launch.py --show-args 2>&1) && ok "${l#* }.launch.py loads" || bad "${l#* }.launch.py: $(tail -1 <<<"$e")"; done
    ros2 launch slam_toolbox online_async_launch.py --show-args 2>&1 | grep -q autostart && ok "slam_toolbox starts by itself" || bad "slam_toolbox has no autostart here"
    exit $f' && echo && echo "DONE" || { echo; echo "Finished with problems, see BAD above."; return 1; }
}
main 2>&1 | tee "$OUT"; exit "${PIPESTATUS[0]}"
