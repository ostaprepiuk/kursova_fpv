#!/usr/bin/env bash
set -o pipefail
RUN_ID="${1:-$(date +%Y%m%d_%H%M%S)}"
source "$(dirname "$0")/env.sh"
build_workspace
start_display
OUT="$WS/logs/runs/${RUN_ID}_T1_system_check"
mkdir -p "$OUT"
start_simulation "$OUT/sim.log"
ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$WS/install/uav_mission/share/uav_mission/config/slam.yaml" use_sim_time:=true >"$OUT/slam.log" 2>&1 &
SLAM_PID=$!
wait_for_topic /map 120
sleep 8
REPORT="$OUT/check.txt"
{
  echo "== T1 system check $(date -Iseconds)"
  echo "== nodes"; ros2 node list
  echo "== topics"; ros2 topic list -t
  status=0
  for t in /ap/v1/status /odometry /scan /map /tf /clock; do
    if timeout 15 ros2 topic echo --once "$t" >/dev/null 2>&1; then echo "OK   topic $t"; else echo "FAIL topic $t"; status=1; fi
  done
  services="$(ros2 service list)"
  for s in /ap/v1/prearm_check /ap/v1/mode_switch /ap/v1/arm_motors /ap/v1/experimental/takeoff; do
    if echo "$services" | grep -qx "$s"; then echo "OK   service $s"; else echo "FAIL service $s"; status=1; fi
  done
  python3 "$WS/scripts/tf_check.py" odom:base_link base_link:base_scan map:odom || status=1
  echo "== tf frames"; timeout 10 ros2 topic echo --once /tf --field transforms 2>/dev/null | grep -E "frame_id" | sort -u
  echo "== prearm"; timeout 20 ros2 service call /ap/v1/prearm_check std_srvs/srv/Trigger || status=1
  echo "== scan sample"; timeout 10 ros2 topic echo --once /scan --field range_max
  echo "== map info"; timeout 10 ros2 topic echo --once /map --field info
  echo "== RESULT: $([ $status -eq 0 ] && echo READY || echo NOT_READY)"
} >"$REPORT" 2>&1
cat "$REPORT"
echo "ok" > "$OUT/DONE"
kill $SLAM_PID $SIM_PID 2>/dev/null || true
pkill -f gz 2>/dev/null || true
exit 0
