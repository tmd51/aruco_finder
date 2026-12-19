#!/usr/bin/env bash
# ros2_cleanup_v2.sh (19 Dec 2026) - one ROS 2 install, one clean workspace
# v2: ROS is still loaded on demand with "ws", as before (v1 loaded it in every terminal)
#
#   bash ros2_cleanup_v2.sh            check only: changes nothing, saves a report
#   bash ros2_cleanup_v2.sh apply      do the cleanup (asks first)
#   bash ros2_cleanup_v2.sh undo       put everything back the way it was
#
# What apply does:
#   1. installs the missing ROS packages with apt (stops here if that fails)
#   2. moves ~/ros2_jazzy (the April source build) into ~/ros2_old/<stamp>/
#   3. moves the stale parts of ~/ros2_ws into the same place
#   4. fixes the "ws" alias in ~/.bashrc so it loads /opt/ros/jazzy and ~/ros2_ws
#   5. rebuilds ~/ros2_ws against /opt/ros/jazzy and checks the result
# Nothing is deleted. ~/aruco_finder and its venv are not touched.

set -o pipefail
VERSION="ros2_cleanup v2"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
STAMP="$(date +%Y%m%d_%H%M%S)"
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
SRC_BUILD="$HOME/ros2_jazzy"
WS="$HOME/ros2_ws"
OLD="$HOME/ros2_old"
LAST="$OLD/last_apply"          # holds the path of the newest archive
RC="$HOME/.bashrc"

PKGS=(ros-jazzy-desktop ros-jazzy-slam-toolbox ros-jazzy-robot-localization
      ros-jazzy-xacro ros-jazzy-joint-state-publisher
      ros-jazzy-joint-state-publisher-gui python3-colcon-common-extensions)

# parts of ~/ros2_ws to archive. xacro and joint_state_publisher are source
# copies that apt replaces; robot_description is the earlier six_by_six export;
# tag_finder has no code in it.
WS_STALE=(build install log venv src/xacro src/joint_state_publisher
          src/robot_description src/tag_finder)

# a line that sources ROS, either workspace, or the workspace venv
SOURCE_RE='(^|[[:space:];&|"])(source|\.)[[:space:]]+[^#]*(/opt/ros/|ros2_jazzy|ros2_ws)'

say()  { printf '%s\n' "$*"; }
die()  { printf '\nSTOPPED: %s\n' "$*" >&2; exit 1; }
have() { dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q 'install ok installed'; }
clean() {                       # run a command in a shell with no old ROS paths
  env -i HOME="$HOME" USER="${USER:-}" TERM="${TERM:-xterm}" LANG="${LANG:-C.UTF-8}" \
      PATH="${CLEAN_PATH:-/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin}" \
      ROS_SETUP="$ROS_SETUP" WS="$WS" bash --noprofile --norc -c "$1"
}

check() {
  say "$VERSION - check   $(date)"
  say ""
  say "== system"
  . /etc/os-release 2>/dev/null; say "  ${PRETTY_NAME:-unknown}, $(uname -m), $(nproc) cores"
  free -h 2>/dev/null | awk '/^Mem/{print "  memory " $2 ", free " $7}'
  df -h "$HOME" | awk 'NR==2{print "  disk free " $4 " of " $2}'
  say ""
  say "== ROS installs"
  [ -f "$ROS_SETUP" ] && say "  apt install:   $ROS_SETUP" || say "  apt install:   MISSING ($ROS_SETUP)"
  if [ -d "$SRC_BUILD" ]; then say "  source build:  $SRC_BUILD  ($(du -sh "$SRC_BUILD" 2>/dev/null | cut -f1))"
  else say "  source build:  none"; fi
  if grep -q "ros2_jazzy" "$WS/install/setup.sh" 2>/dev/null; then
    say "  ~/ros2_ws is built on the SOURCE build"
  elif [ -f "$WS/install/setup.sh" ]; then say "  ~/ros2_ws is not chained to the source build"; fi
  say ""
  say "== apt packages"
  local p; for p in "${PKGS[@]}" ros-jazzy-navigation2 ros-jazzy-ros-gz; do
    have "$p" && say "  ok       $p" || say "  missing  $p"; done
  say "  (navigation2 and ros-gz are listed for information, apply does not install them)"
  say ""
  say "== this terminal"
  say "  ROS_DISTRO=${ROS_DISTRO:-not set}"
  say "  ros2 command: $(command -v ros2 || echo none)"
  say "  source-build entries in AMENT_PREFIX_PATH: $(tr ':' '\n' <<<"${AMENT_PREFIX_PATH:-}" | grep -c ros2_jazzy)"
  say "  apt entries in AMENT_PREFIX_PATH:          $(tr ':' '\n' <<<"${AMENT_PREFIX_PATH:-}" | grep -c '^/opt/ros')"
  say ""
  say "== shell startup lines that mention ROS"
  local f; for f in .bashrc .bash_aliases .profile .bash_profile .zshrc; do
    [ -f "$HOME/$f" ] && grep -nE 'ros2_|/opt/ros|ROS_|RMW_|AMENT_|COLCON_' "$HOME/$f" | sed "s|^|  ~/$f:|"; done
  say ""
  say "== workspace packages (~/ros2_ws/src)"
  ls "$WS/src" 2>/dev/null | sed 's/^/  /'
  say ""
  say "== system Python (what ROS nodes run on)"
  local m; for m in numpy cv2 serial lgpio board adafruit_lsm6ds adafruit_vl53l4cd; do
    clean "/usr/bin/python3 -c 'import $m; print(\"  ok       $m\", getattr($m, \"__version__\", \"\"))' 2>/dev/null || echo '  missing  $m'"; done
  say ""
  say "== graphics (Gazebo needs OpenGL 3.3 or newer)"
  if command -v glxinfo >/dev/null && [ -n "${DISPLAY:-}" ]; then
    glxinfo -B 2>/dev/null | grep -E 'OpenGL (renderer|core profile version|version)' | sed 's/^/  /'
  else say "  not checked (no display here, or glxinfo not installed: sudo apt install mesa-utils)"; fi
  say ""
  say "== running now"
  running || say "  nothing ROS or robot related"
}

running() {
  pgrep -af 'ros2 |rviz2|slam_toolbox|map_drive_test|race_runner|circle_survey' 2>/dev/null \
    | grep -vE 'ros2_cleanup|_ros2_daemon|pgrep' | sed 's/^/  /'
}

fix_bashrc() {                  # $1 = file in, $2 = file out
  awk -v re="$SOURCE_RE" '
    /^# >>> aruco ros2 >>>/ {skip=1}
    skip { if (/^# <<< aruco ros2 <<</) skip=0; next }
    /^[[:space:]]*#/ {print; next}
    $0 ~ re {print ":  # [ros2_cleanup] " $0; next}
    {print}' "$1" > "$2"
  cat >> "$2" <<'EOF'
# >>> aruco ros2 >>>
# type "ws" to load ROS 2 and go to the workspace
alias ws="source /opt/ros/jazzy/setup.bash && cd ~/ros2_ws && source install/local_setup.bash"
# <<< aruco ros2 <<<
EOF
}

archive() {                     # move $1 into the archive and write it down
  [ -e "$1" ] || return 0
  local dst="$ARC/${1#"$HOME"/}"
  mkdir -p "$(dirname "$dst")" && mv "$1" "$dst" || die "could not move $1. Run: bash $0 undo"
  printf '%s\t%s\n' "$1" "$dst" >> "$ARC/manifest.tsv"
  say "  moved ${1/#$HOME/\~}"
}

apply() {
  [ "$(id -u)" -ne 0 ] || die "run this as yourself, not with sudo"
  [ -f "$ROS_SETUP" ] || die "$ROS_SETUP is missing, so the source build is the only ROS here"
  have ros-jazzy-ros-base || have ros-jazzy-desktop || die "/opt/ros/jazzy is there but apt does not list it"
  [ ! -e "$LAST" ] || die "apply has already been run (see $(cat "$LAST")). Use undo first to run it again."
  if running; then die "close the programs above first"; fi

  say "This will:"
  say "  - install with apt: ${PKGS[*]}"
  say "  - move ~/ros2_jazzy and the stale parts of ~/ros2_ws to ~/ros2_old/$STAMP"
  say "  - point the ws alias in ~/.bashrc at the apt ROS (a copy is kept there too)"
  say "  - rebuild ~/ros2_ws"
  if [ "${YES:-}" != 1 ]; then read -r -p "Go ahead? [y/N] " a; [[ "$a" == [yY] ]] || { say "Nothing changed."; exit 0; }; fi

  say ""; say "[1/5] apt packages"
  sudo apt-get update || die "apt update failed. Nothing has been moved."
  sudo apt-get install -y "${PKGS[@]}" || die "apt install failed. Nothing has been moved."

  ARC="$OLD/$STAMP"; mkdir -p "$ARC" || die "could not make $ARC"
  : > "$ARC/manifest.tsv"; echo "$ARC" > "$LAST"
  pkill -f _ros2_daemon 2>/dev/null

  say ""; say "[2/5] source build"; archive "$SRC_BUILD"
  say ""; say "[3/5] old workspace parts"
  local p; for p in "${WS_STALE[@]}"; do archive "$WS/$p"; done

  say ""; say "[4/5] ~/.bashrc"
  touch "$RC"; cp -p "$RC" "$ARC/bashrc.before"
  fix_bashrc "$RC" "$ARC/bashrc.new"
  if bash -n "$ARC/bashrc.new"; then
    cat "$ARC/bashrc.new" > "$RC"
    say "  disabled:"; grep -F '[ros2_cleanup]' "$RC" | sed 's/^/    /' || say "    (nothing)"
  else say "  NOT changed: the edit would have broken the file. Send me the check report."; fi

  say ""; say "[5/5] rebuild and check"
  clean 'source "$ROS_SETUP" && cd "$WS" && colcon build --symlink-install' || die "the build failed. Copy the text above to Claude, or run: bash $0 undo"
  verify
}

verify() {
  local bad=0
  clean 'source "$ROS_SETUP" && source "$WS/install/local_setup.bash"
    f=0
    case "$AMENT_PREFIX_PATH" in *ros2_jazzy*) echo "  BAD  source build still on the path"; f=1;; *) echo "  ok   only the apt ROS is on the path";; esac
    for p in slam_toolbox robot_localization rviz2 xacro aruco_mecanum_description; do
      ros2 pkg prefix $p >/dev/null 2>&1 && echo "  ok   $p" || { echo "  BAD  $p not found"; f=1; }; done
    x="$WS/src/aruco_mecanum_description/urdf/aruco_mecanum.urdf.xacro"
    xacro "$x" >/dev/null 2>&1 && echo "  ok   robot model loads" || { echo "  BAD  robot model does not load"; f=1; }
    exit $f' || bad=1
  say ""
  [ $bad = 0 ] && say "DONE. Open a new terminal and type: ws" \
               || say "Finished with problems, see BAD above. To go back: bash $0 undo"
  return $bad
}

undo() {
  [ -f "$LAST" ] || die "nothing to undo"
  ARC="$(cat "$LAST")"; [ -f "$ARC/manifest.tsv" ] || die "no manifest in $ARC"
  if running; then die "close the programs above first"; fi
  local src dst keep="$ARC/after_cleanup"
  while IFS=$'\t' read -r src dst; do
    if [ -e "$src" ]; then
      mkdir -p "$(dirname "$keep/${src#"$HOME"/}")" && mv "$src" "$keep/${src#"$HOME"/}" || die "could not set aside $src"
    fi
    mkdir -p "$(dirname "$src")" && mv "$dst" "$src" && say "  restored ${src/#$HOME/\~}" || die "could not restore $src"
  done < "$ARC/manifest.tsv"
  if [ -f "$ARC/bashrc.before" ]; then
    if cmp -s "$RC" "$ARC/bashrc.new"; then cat "$ARC/bashrc.before" > "$RC"; say "  restored ~/.bashrc"
    elif ! cmp -s "$RC" "$ARC/bashrc.before"; then say "  ~/.bashrc was edited since, so it is left alone. The old one: $ARC/bashrc.before"; fi
  fi
  rm -f "$LAST"
  say "Undone. apt packages stay installed (they do no harm). Open a new terminal."
}

case "${1:-check}" in
  check) check 2>&1 | tee "$HERE/ros2_check_$STAMP.txt"; say ""; say "Report saved: $HERE/ros2_check_$STAMP.txt" ;;
  apply) apply 2>&1 | tee "$HERE/ros2_apply_$STAMP.txt"; exit "${PIPESTATUS[0]}" ;;
  undo)  undo ;;
  *) say "usage: bash ros2_cleanup_v2.sh [check|apply|undo]"; exit 2 ;;
esac
