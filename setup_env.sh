#!/usr/bin/env bash
# Source in every terminal used for this project:  source ~/Workspaces/pick_and_place_kinova/setup_env.sh
# Keeps ROS 2 DDS traffic on localhost (CycloneDDS) for this project only.
_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$HOME/hw9_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://${_dir}/config/cyclonedds_localhost.xml"
echo "[kinova_pick_place] RMW=${RMW_IMPLEMENTATION}  CYCLONEDDS_URI=${CYCLONEDDS_URI}  ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
