#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
cd /workspace/micro_ros_testing
if [ ! -f install/setup.bash ]; then
  colcon build --symlink-install
fi
exec bash
