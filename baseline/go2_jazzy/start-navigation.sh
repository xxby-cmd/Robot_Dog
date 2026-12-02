#!/usr/bin/env bash
set -eo pipefail
mkdir -p "$HOME/.cache"
exec 9>"$HOME/.cache/robotdog-navigation.launch.lock"
flock -n 9 || { echo '已有导航服务运行'; exit 1; }
# The caller must distinguish our successful launch from a failed lock attempt.
if [ -n "${ROBOTDOG_NAVIGATION_OWNER_FILE:-}" ]; then
  printf '%s\n' "$$" > "$ROBOTDOG_NAVIGATION_OWNER_FILE"
fi
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=42
exec ros2 launch unitree_go2_sim navigation_launch.py
