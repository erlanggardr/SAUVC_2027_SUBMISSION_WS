#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash

# Keep each simulation isolated; use a fresh process group for cleanup.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-78}"
export GZ_PARTITION="submission-$$"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p logs
if ss -ltn | grep -q ':5760 '; then
  echo "SITL port occupied; refusing to start."
  exit 1
fi
if ss -lun | grep -q ':9002 '; then
  echo "Gazebo JSON port occupied; refusing to start."
  exit 1
fi
exec 9>"${HOME}/.submission-e2e.lock"
flock -n 9 || { echo "Another submission test is running"; exit 1; }

setsid scripts/sim.sh > logs/test-simulation.log 2>&1 &
sim=$!
setsid ros2 launch banyu_submission mission.launch.py > logs/test-fsm.log 2>&1 &
fsm=$!
cleanup() {
  kill -INT -- "-$fsm" "-$sim" 2>/dev/null || true
  sleep 3
  kill -TERM -- "-$fsm" "-$sim" 2>/dev/null || true
  sleep 2
  kill -KILL -- "-$fsm" "-$sim" 2>/dev/null || true
  wait "$fsm" "$sim" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
timeout 220 python3 -u scripts/test_mission.py
