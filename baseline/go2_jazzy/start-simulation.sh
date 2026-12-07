#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/robot/ros2_ws/install/setup.bash
LD_LIBRARY_PATH="$(python3 /home/robot/bin/control_clock.py env)"
export LD_LIBRARY_PATH
export ROS_DOMAIN_ID=42
export QT_X11_NO_MITSHM=1
exec ros2 launch unitree_go2_sim unitree_go2_launch.py \
  rviz:=false walking_only:=true \
  disable_camera:=true disable_d455:=true disable_lidar_l1:=true disable_velodyne_lidar:=true "$@"
