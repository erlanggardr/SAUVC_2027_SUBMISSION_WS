#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=77
# Refuse to start if an existing SITL is using the test port.
if ss -ltn | grep -q ':5760 '; then echo 'SITL port occupied'; exit 1; fi
scripts/sim.sh > logs/test-simulation.log 2>&1 &
sim=$!
ros2 launch banyu_submission mission.launch.py > logs/test-fsm.log 2>&1 &
fsm=$!
trap 'kill -TERM "$fsm" "$sim" 2>/dev/null || true; wait || true' EXIT
timeout 210 python3 -u scripts/test_mission.py
