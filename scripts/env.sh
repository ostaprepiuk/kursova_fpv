export DISPLAY=:99
export QT_X11_NO_MITSHM=1
export LIBGL_ALWAYS_SOFTWARE=1
export XDG_RUNTIME_DIR=/tmp/runtime-root
export PYTHONDONTWRITEBYTECODE=1
export RCUTILS_COLORIZED_OUTPUT=0
mkdir -p "$XDG_RUNTIME_DIR" && chmod 700 "$XDG_RUNTIME_DIR"
set +u
source /opt/ros/humble/setup.bash
source /opt/ardu_ws/install/setup.bash
[ -f /workspace/kursova/install/setup.bash ] && source /workspace/kursova/install/setup.bash
WS=/workspace/kursova
SPAWN_X="${SPAWN_X:-7.0}"
SPAWN_Y="${SPAWN_Y:-0.0}"

wait_for_topic() {
  local topic="$1" timeout="${2:-180}" t=0
  until ros2 topic list 2>/dev/null | grep -qx "$topic"; do
    sleep 2; t=$((t + 2))
    if [ "$t" -ge "$timeout" ]; then echo "timeout waiting for $topic"; return 1; fi
  done
  echo "topic $topic is available"
}

start_display() {
  if ! xdpyinfo -display "$DISPLAY" >/dev/null 2>&1; then
    Xvfb "$DISPLAY" -screen 0 1280x800x24 -ac +extension GLX +render -noreset >/tmp/xvfb.log 2>&1 &
    until xdpyinfo -display "$DISPLAY" >/dev/null 2>&1; do sleep 0.2; done
  fi
}

start_vnc() {
  mkdir -p "$HOME/.fluxbox"
  printf '[app] (name=.*)\n  [Maximized] {yes}\n  [Deco] {NONE}\n[end]\n' > "$HOME/.fluxbox/apps"
  fluxbox >/tmp/fluxbox.log 2>&1 &
  x11vnc -display "$DISPLAY" -forever -shared -nopw -localhost -rfbport 5900 -noxdamage -wait 50 -defer 50 >/tmp/x11vnc.log 2>&1 &
  websockify --web=/usr/share/novnc 6080 localhost:5900 >/tmp/novnc.log 2>&1 &
}

start_simulation() {
  local log="$1"
  echo "starting Gazebo + ArduPilot SITL, spawn ($SPAWN_X, $SPAWN_Y)"
  mkdir -p /tmp/sitl && cd /tmp/sitl
  ros2 launch ardupilot_gz_bringup iris_maze.launch.py \
    use_gz_sim_server:=true use_gz_sim_gui:=false rviz:=false \
    spawn_robot:=true use_dds_agent:=true use_gz_tf:=true lidar_dim:=2 \
    x:="$SPAWN_X" y:="$SPAWN_Y" >"$log" 2>&1 &
  SIM_PID=$!
  cd "$WS"
  wait_for_topic /ap/v1/status 240 && wait_for_topic /scan 120 && wait_for_topic /odometry 60
}

build_workspace() {
  cd "$WS"
  colcon build --packages-select uav_mission --symlink-install >/tmp/colcon_build.log 2>&1 || { cat /tmp/colcon_build.log; return 1; }
  source "$WS/install/setup.bash"
}
