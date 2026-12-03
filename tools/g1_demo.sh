#!/usr/bin/env bash
# One command for the demo. Run on the robot after logging in (any shell; ROS is sourced here).
#
#   ~/g1_demo.sh                 robot at the mapping start spot
#   ~/g1_demo.sh -5 0.8 0        robot elsewhere: rough X Y (m) and YAW (deg) in the map
#   ~/g1_demo.sh --no-reloc      SLAM already localized (e.g. only the software was restarted)
#   ~/g1_demo.sh --dry-run       everything except walking
#
# Steps: stop leftovers from an earlier run -> LiDAR/SLAM services on -> relocalize ->
# start bringup + Nav2 + dashboard together. Ctrl-C stops everything. The robot starts DISARMED.

RELOC=1; BACKEND=unitree; GUESS=()
SLAM_MAP="${SLAM_MAP:-/home/unitree/test1.pcd}"   # saved Unitree SLAM map (internal computer)
for a in "$@"; do
  case "$a" in
    --no-reloc) RELOC=0 ;;
    --dry-run) BACKEND=dry_run ;;
    -h|--help) sed -n 2,11p "$0"; exit 0 ;;
    *) GUESS+=("$a") ;;
  esac
done

source /opt/ros/foxy/setup.bash
source ~/g1_ws/install/setup.bash

# helper scripts: ~/<name> if present (older setups), else this repo's tools/ folder
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
tool() {
  for d in "$HOME" "$HERE" $HOME/g1_ws/src/*/tools; do
    [ -f "$d/$1" ] && { echo "$d/$1"; return; }
  done
  echo "$1"
}
say() { echo -e "\n\033[1;36m== $*\033[0m"; }

say "1/4 stopping leftovers from an earlier run"
# only OUR processes (user unitree; our package and ROS Nav2 binaries) - never Unitree's services
for p in "ros2 launch g1_autonomy" "/lib/g1_autonomy/" "/opt/ros/foxy/lib/nav2_"; do
  pkill -u "$(id -u)" -f "$p" 2>/dev/null
done
sleep 2

say "2/4 LiDAR and SLAM services"
python3 "$(tool svc_switch.py)" on
python3 "$(tool svc_list.py)" | grep -E "lidar_driver|unitree_slam"

if [ "$RELOC" = 1 ]; then
  say "3/4 relocalizing in the saved map ${GUESS[*]:-(at the mapping start spot)}"
  OUT=$(python3 "$(tool slam_tool.py)" reloc "$SLAM_MAP" "${GUESS[@]}" 2>&1)
  echo "$OUT"
  if ! echo "$OUT" | grep -q '"succeed":true'; then
    echo -e "\n\033[1;31mRelocalization failed.\033[0m Give a better guess, e.g.:  ~/g1_demo.sh -5 0.8 0"
    echo "(X = m forward/back of the mapping start, Y = m left/right, YAW = degrees)"
    exit 1
  fi
  sleep 3
else
  say "3/4 relocalization skipped (--no-reloc)"
fi

IP=$(hostname -I | tr ' ' '\n' | grep -m1 '^192\.168\.1\.' || hostname -I | awk '{print $1}')
say "4/4 starting bringup + Nav2 + dashboard  (backend: $BACKEND)"
echo "   Dashboard:  http://${IP}:8080   (Nav2 comes up about 6 s after the rest)"
echo "   The robot starts DISARMED: press Arm on the page. Ctrl-C here stops everything."
exec ros2 launch g1_autonomy demo.launch.py backend:=$BACKEND
