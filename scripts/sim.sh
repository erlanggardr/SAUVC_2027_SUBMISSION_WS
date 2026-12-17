#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source "$HOME/Desktop/SAUVC_2027_ROS2WS/install/setup.bash"
source install/local_setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-78}"
export PATH="$HOME/ardupilot/build/sitl/bin:$PATH"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/ardupilot_gazebo/build"
export GZ_SIM_RESOURCE_PATH="$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds:${GZ_SIM_RESOURCE_PATH:-}"
exec ros2 launch banyu_gazebo sim.launch.py \
  world:=qualification gui:=false headless_rendering:=true \
  sub_defaults:="$HOME/ardupilot/Tools/autotest/default_params/sub-6dof.parm" \
  mavros_params_file:="$PWD/src/banyu_submission/config/mavros.yaml"
