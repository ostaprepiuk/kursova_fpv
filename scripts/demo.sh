#!/usr/bin/env bash
set -eo pipefail
SCENARIO="${1:-demo}"
source "$(dirname "$0")/env.sh"
build_workspace
start_display
start_vnc
mkdir -p "$WS/logs/demo"
gz sim -g >/tmp/gz_gui.log 2>&1 &
start_simulation "$WS/logs/demo/sim.log"
sleep 10
bash "$WS/scripts/gui_view.sh" top >/dev/null 2>&1 || true
sleep 5
echo "Gazebo view: http://localhost:6090/vnc.html"
ros2 launch uav_mission mission.launch.py scenario:="$SCENARIO" output_root:="$WS/logs/demo" run_id:="$(date +%Y%m%d_%H%M%S)" 2>&1 | tee "$WS/logs/demo/mission_${SCENARIO}.log"
