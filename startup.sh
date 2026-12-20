#!/usr/bin/env bash
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
mkdir -p "$DIR/logs"

echo "[1/3] Cleaning up stale Gazebo/ROS processes..."
pkill -f "gz sim" 2>/dev/null || true
pkill -f "parameter_bridge" 2>/dev/null || true
pkill -f "vision_detect_trace.py" 2>/dev/null || true
sleep 1

echo "[2/3] Sourcing ROS 2 Jazzy..."
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
  source "$HOME/ros2_ws/install/setup.bash"
fi

echo "[3/3] Launching Rubicon World + adaptive_rover..."
ros2 launch "$DIR/launch/sim.launch.py" > "$DIR/logs/sim.log" 2>&1 &
SIM_PID=$!

echo "Waiting for simulation topics (check $DIR/logs/sim.log if stalled)..."
sleep 6
echo "Simulation started (PID: $SIM_PID)."
echo "Test forward drive anytime with:"
echo "  gz topic -t /cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.8}'"
echo "Press Ctrl+C to stop this script (Gazebo will keep running)."
wait $SIM_PID
