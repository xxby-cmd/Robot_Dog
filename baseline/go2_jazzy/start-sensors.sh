#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/robot/ros2_ws/install/setup.bash
LD_LIBRARY_PATH="$(python3 /home/robot/bin/control_clock.py env)"
export LD_LIBRARY_PATH
export ROS_DOMAIN_ID=42
export QT_X11_NO_MITSHM=1
export DISPLAY="${DISPLAY:-:0}"
if [ "${ROBOTDOG_SCENE:-default}" = classroom ]; then
  exec ros2 launch unitree_go2_sim sensors_launch.py "world:=$(ros2 pkg prefix --share unitree_go2_description)/worlds/classroom.sdf" "$@"
fi
exec ros2 launch unitree_go2_sim sensors_launch.py "$@"
