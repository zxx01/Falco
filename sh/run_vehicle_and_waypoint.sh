#!/usr/bin/env bash
set -euo pipefail

WORKSPACE_DIR="$(cd "$(dirname "$0")/../../.." && pwd)"
echo "Workspace directory: $WORKSPACE_DIR"


CMD1="cd '$WORKSPACE_DIR' && source devel/setup.bash && roslaunch local_planner real_robot_fastlio.launch"
CMD2="cd '$WORKSPACE_DIR' && source devel/setup.bash && rosrun local_planner rviz_goal_to_waypoint.py"

open_in_new_terminal() {
  local title="$1"
  local cmd="$2"

  if command -v gnome-terminal >/dev/null 2>&1; then
    gnome-terminal --title="$title" -- bash -lc "$cmd; exec bash"
  elif command -v x-terminal-emulator >/dev/null 2>&1; then
    x-terminal-emulator -e bash -lc "$cmd; exec bash"
  elif command -v konsole >/dev/null 2>&1; then
    konsole --new-tab -p tabtitle="$title" -e bash -lc "$cmd; exec bash"
  elif command -v xfce4-terminal >/dev/null 2>&1; then
    xfce4-terminal --title="$title" -e "bash -lc \"$cmd; exec bash\""
  elif command -v xterm >/dev/null 2>&1; then
    xterm -T "$title" -e bash -lc "$cmd; exec bash"
  else
    echo "No supported terminal emulator found."
    echo "Please run these commands manually in two terminals:"
    echo
    echo "Terminal 1:"
    echo "cd '$WORKSPACE_DIR'"
    echo "source devel/setup.bash"
    echo "roslaunch vehicle_simulator system.launch"
    echo
    echo "Terminal 2:"
    echo "cd '$WORKSPACE_DIR'"
    echo "python src/local_planner/scripts/rviz_goal_to_waypoint.py"
    exit 1
  fi
}

open_in_new_terminal "vehicle_simulator" "$CMD1"

# Give ROS master and simulator a moment to start before running the waypoint script.
sleep 2

open_in_new_terminal "rviz_goal_to_waypoint" "$CMD2"

echo "Started both commands in separate terminals."
