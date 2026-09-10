#!/bin/bash
# Bring up the Gazebo simulation (UR5e + RealSense D455).
# Usage:
#   TARGET=bunny OCC=panels2 ./run_gz_sim.sh
#   TARGET=tomato OCC=panels2 TOMATO_TARGET=blossom ./run_gz_sim.sh

set -e
ROS2_WS="$HOME/ros2_ws"

if [ ! -f "$ROS2_WS/install/setup.bash" ]; then
    echo "[ERROR] $ROS2_WS/install/setup.bash not found."
    echo "        Build the workspace first: cd $ROS2_WS && colcon build"
    exit 1
fi

source /opt/ros/jazzy/setup.bash
source "$ROS2_WS/install/setup.bash"
export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$ROS2_WS/install/ur5e_d455_description/share"

echo "[run_gz_sim.sh] TARGET=${TARGET:-bunny} OCC=${OCC:-panels2}"

ros2 launch ur5e_d455_description move_group_gz_ur5e.launch.py
