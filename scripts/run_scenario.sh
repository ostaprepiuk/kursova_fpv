#!/usr/bin/env bash
set -eo pipefail
SCENARIO="${1:-T2}"
RUN_ID="${2:-$(date +%Y%m%d_%H%M%S)}"
source "$(dirname "$0")/env.sh"
build_workspace
start_display
OUT="$WS/logs/runs"
mkdir -p "$OUT"
TMP="$WS/logs/tmp_${RUN_ID}_${SCENARIO}"
mkdir -p "$TMP"
start_simulation "$TMP/sim.log"
sleep 5
echo "running scenario $SCENARIO (id $RUN_ID)"
ros2 launch uav_mission mission.launch.py scenario:="$SCENARIO" run_id:="$RUN_ID" output_root:="$OUT" >"$TMP/mission.log" 2>&1 &
MISSION_PID=$!
deadline=$(( $(date +%s) + ${RUN_TIMEOUT:-1500} ))
result=""
while [ "$(date +%s)" -lt "$deadline" ]; do
  done_file=$(ls "$OUT"/"${RUN_ID}"_*/DONE 2>/dev/null | head -n1 || true)
  if [ -n "$done_file" ]; then result="$(cat "$done_file")"; break; fi
  if ! kill -0 "$MISSION_PID" 2>/dev/null; then result="mission_process_exited"; break; fi
  sleep 3
done
[ -z "$result" ] && result="timeout"
sleep 3
RUN_DIR=$(ls -d "$OUT"/"${RUN_ID}"_* 2>/dev/null | head -n1 || true)
[ -z "$RUN_DIR" ] && RUN_DIR="$OUT/${RUN_ID}_${SCENARIO}" && mkdir -p "$RUN_DIR"
kill -INT "$MISSION_PID" 2>/dev/null || true
sleep 4
cp "$TMP"/*.log "$RUN_DIR"/ 2>/dev/null || true
rm -rf "$TMP"
echo "scenario $SCENARIO finished: $result -> $RUN_DIR"
kill "$SIM_PID" 2>/dev/null || true
pkill -f gz 2>/dev/null || true
pkill -f arducopter 2>/dev/null || true
exit 0
