#!/bin/bash
# Runs the GP2 patrol in one Gazebo world and saves the log in evidence/demo.log.
# Usage: ./run_demo.sh [patrol|patrol_doors_swapped]   (default: patrol)
# Set GUI=true to open the Gazebo window.

WORLD="${1:-patrol}"
GUI="${GUI:-false}"
ROOT="$(cd "$(dirname "$0")" && pwd)"

# The workspace root is the folder that holds install/: this folder, or one above it.
WS="$ROOT"
while [ "$WS" != "/" ] && [ ! -f "$WS/install/setup.bash" ]; do
    WS="$(dirname "$WS")"
done
if [ ! -f "$WS/install/setup.bash" ]; then
    echo "No install/setup.bash found. Build the workspace first: colcon build"
    exit 1
fi

source /opt/ros/jazzy/setup.bash
# The workspace that holds gp2_bringup (the course repo), if it is there.
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
    source "$HOME/ros2_ws/install/setup.bash"
fi
source "$WS/install/setup.bash"

mkdir -p "$ROOT/evidence"

# Gazebo needs about 40 s to start, and the patrol about 65 s: 150 s is enough.
timeout -s INT 150 ros2 launch gp2_patrol gp2_launch.py world:="$WORLD" gui:="$GUI" \
    > "$ROOT/evidence/demo.log" 2>&1

echo "world: $WORLD"
grep -E "mission_node.*(checkpoint|objects|patrol complete|paused|resumed)" "$ROOT/evidence/demo.log"
echo "full log: $ROOT/evidence/demo.log"
