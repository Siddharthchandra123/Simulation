#!/usr/bin/env bash
set -e

MODE="${1:---vision}"
WS_DIR="$HOME/ros2_ws"
PKG_DIR="$WS_DIR/src/adaptive_rover_sim"
LOG_DIR="$PKG_DIR/logs"
VENV_PY="$HOME/venv/bin/python3"
VISION_SCRIPT="$PKG_DIR/rl/vision_detect_trace.py"
PPO_SCRIPT="$PKG_DIR/rl/train_ppo.py"

mkdir -p "$LOG_DIR"

if [ ! -f "$VENV_PY" ]; then
    VENV_PY="python3"
fi

# 1. Source ROS 2 Jazzy
source /opt/ros/jazzy/setup.bash

# 2. Ensure adaptive_rover_sim is built and sourced
if [ -f "$WS_DIR/install/setup.bash" ]; then
    source "$WS_DIR/install/setup.bash"
fi

if ! ros2 pkg list 2>/dev/null | grep -q "^adaptive_rover_sim$"; then
    echo "[startup] Package 'adaptive_rover_sim' not found. Building workspace..."
    cd "$WS_DIR"
    colcon build --packages-select adaptive_rover_sim
    source "$WS_DIR/install/setup.bash"
    cd "$PKG_DIR"
fi

cleanup() {
    echo ""
    echo "[startup] Shutting down simulation & nodes..."
    pkill -f vision_detect_trace.py 2>/dev/null || true
    pkill -f train_ppo.py 2>/dev/null || true
    if [ -n "$LAUNCH_PID" ]; then
        kill "$LAUNCH_PID" 2>/dev/null || true
    fi
    exit 0
}
trap cleanup INT TERM EXIT

# 3. Clear any stale processes
pkill -f vision_detect_trace.py 2>/dev/null || true

# 4. Launch Gazebo Harmonic simulation
LAUNCH_FILE="$PKG_DIR/launch/sim.launch.py"
echo "[startup] Launching Gazebo Harmonic simulation..."
if [ -f "$LAUNCH_FILE" ]; then
    ros2 launch "$LAUNCH_FILE" > "$LOG_DIR/sim.log" 2>&1 &
else
    ros2 launch adaptive_rover_sim sim.launch.py > "$LOG_DIR/sim.log" 2>&1 &
fi
LAUNCH_PID=$!

# 5. Wait for camera & LiDAR topics
echo "[startup] Waiting for /camera/image_raw and /scan..."
READY=0
for i in $(seq 1 30); do
    if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
        echo "[startup] ERROR: Simulation exited early! Last log lines:"
        tail -n 20 "$LOG_DIR/sim.log"
        exit 1
    fi
    if ros2 topic list 2>/dev/null | grep -q "/camera/image_raw" && \
       ros2 topic list 2>/dev/null | grep -q "/scan"; then
        echo "[startup] Sensors are live!"
        READY=1
        break
    fi
    sleep 1
done

if [ "$READY" -eq 0 ]; then
    echo "[startup] WARNING: Timed out waiting for topics. Check $LOG_DIR/sim.log"
fi

sleep 2

# 6. Start selected mode
case "$MODE" in
    --manual)
        echo "[startup] Running in MANUAL mode (Gazebo only). Press Ctrl+C to stop."
        wait "$LAUNCH_PID"
        ;;
    --ppo)
        echo "[startup] Starting PPO training..."
        "$VENV_PY" "$PPO_SCRIPT"
        ;;
    --vision|*)
        echo "[startup] Starting Adaptive Rover Control Center..."
        "$VENV_PY" "$VISION_SCRIPT"
        ;;
esac
