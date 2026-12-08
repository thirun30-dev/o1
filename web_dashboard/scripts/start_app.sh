#!/usr/bin/env bash
# Start rosbridge (local only) and the Optimus app server.
# Run on the Pi next to: ros2 launch optimus_bot bringup.launch.py
# Environment: OPTIMUS_WS (default: ../optimus_ws in this repository), ROS_DOMAIN_ID, ANTHROPIC_API_KEY, PORT
APP_DIR="$(cd "$(dirname "$0")/.." && pwd)"
OPTIMUS_WS="${OPTIMUS_WS:-$APP_DIR/../optimus_ws}"

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
if [ -f "$OPTIMUS_WS/install/setup.bash" ]; then
  source "$OPTIMUS_WS/install/setup.bash"
else
  echo "ERROR: $OPTIMUS_WS/install/setup.bash not found. Set OPTIMUS_WS to your built workspace." >&2
  exit 1
fi
if [ -f "$APP_DIR/.env.server" ]; then set -a; source "$APP_DIR/.env.server"; set +a; fi

PYTHON=python3
[ -x "$APP_DIR/.venv/bin/python" ] && PYTHON="$APP_DIR/.venv/bin/python"

set -m   # without job control, background jobs ignore SIGINT
ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=127.0.0.1 port:=9090 &
BRIDGE=$!
"$PYTHON" "$APP_DIR/server/optimus_server.py" --port "${PORT:-8080}" &
SERVER=$!

stop() {
  trap - INT TERM EXIT
  kill -INT $BRIDGE 2>/dev/null   # ros2 launch stops its nodes on SIGINT
  kill $SERVER 2>/dev/null
  wait
}
trap stop INT TERM EXIT
wait -n
