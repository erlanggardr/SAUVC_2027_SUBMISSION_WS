#!/usr/bin/env bash
# Launch only. Never arm or start the vehicle automatically.
set -eo pipefail
cd "$(dirname "$0")/.."

if [[ $# -lt 1 || -z "$1" ]]; then
  echo "Usage: $0 <MAVROS_FCU_URL> [mission_config:=/absolute/path.yaml]" >&2
  exit 2
fi

fcu_url="$1"
shift
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
# An isolated domain keeps the hardware node away from the default SITL domain 78.
export ROS_DOMAIN_ID="${HARDWARE_ROS_DOMAIN_ID:-79}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

exec ros2 launch banyu_submission hardware.launch.py "fcu_url:=$fcu_url" "$@"
