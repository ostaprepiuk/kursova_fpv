#!/usr/bin/env bash
set -eo pipefail
X="${1:?x}"; Y="${2:?y}"; SIZE="${3:-0.4}"
source "$(dirname "$0")/env.sh"
python3 - "$X" "$Y" "$SIZE" <<'PY'
import subprocess, sys, time
sys.path.insert(0, "/workspace/kursova/src/uav_mission")
from uav_mission.scenario.obstacles import Obstacle, spawn_command
x, y, s = map(float, sys.argv[1:4])
ob = Obstacle(f"manual_{int(time.time())}", x, y, s)
r = subprocess.run(spawn_command(ob), capture_output=True, text=True)
print(r.stdout.strip() or r.stderr.strip())
PY
