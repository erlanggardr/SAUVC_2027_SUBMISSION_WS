#!/usr/bin/env bash
# Launch, wait for preflight, then require an explicit operator START.
set -eo pipefail
cd "$(dirname "$0")/.."

if [[ $# -lt 1 || -z "$1" ]]; then
  echo "Usage: $0 <MAVROS_FCU_URL> [mission_config:=/absolute/path.yaml]" >&2
  exit 2
fi
if [[ ! -t 0 ]]; then
  echo "Run in an interactive terminal; automatic start is disabled." >&2
  exit 2
fi

fcu_url="$1"
shift
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID="${HARDWARE_ROS_DOMAIN_ID:-79}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Use fresh discovery and refuse an existing or ambiguous START service.
start_servers() {
  local info
  info=$(timeout 6s ros2 service info /mission/start --no-daemon --spin-time 0.5 2>&1) || true
  if [[ "$info" == *"Unknown service '/mission/start'"* ]]; then
    echo 0
  elif [[ "$info" =~ Services\ count:\ ([0-9]+) ]]; then
    echo "${BASH_REMATCH[1]}"
  else
    echo "Cannot verify START service: $info" >&2
    return 1
  fi
}

if [[ $(start_servers) != 0 ]]; then
  echo "Refusing launch: START service already exists or discovery failed." >&2
  exit 1
fi

ros2 launch banyu_submission hardware.launch.py "fcu_url:=$fcu_url" "$@" &
launch_pid=$!
trap 'kill -TERM "$launch_pid" 2>/dev/null || true; wait "$launch_pid" 2>/dev/null || true' EXIT
trap 'exit 130' INT TERM

echo "Waiting for hardware preflight..."
deadline=$((SECONDS + 180))
while kill -0 "$launch_pid" 2>/dev/null; do
  servers=$(start_servers) || exit 1
  [[ "$servers" == 1 ]] && break
  if [[ "$servers" != 0 || $SECONDS -ge $deadline ]]; then
    echo "Preflight timed out or multiple START services found." >&2
    exit 1
  fi
  sleep 1
done

while kill -0 "$launch_pid" 2>/dev/null; do
  echo "Preflight passed. Confirm pool clearance, select ALT_HOLD and arm manually."
  read -r -p "Type START and press Enter to start the 3-second countdown: " answer || break
  [[ "$answer" == START ]] || { echo "Not confirmed. Mission remains idle."; continue; }
  echo "Countdown (press any key to cancel):"
  for seconds in 3 2 1; do
    echo "$seconds..."
    if read -r -s -n 1 -t 1; then
      echo "Countdown cancelled."
      continue 2
    else
      # A timeout is expected; EOF or interrupted input is not confirmation.
      [[ $? -gt 128 ]] || break 2
    fi
  done

  if ! kill -0 "$launch_pid" 2>/dev/null || [[ $(start_servers) != 1 ]]; then
    echo "START service unavailable or ambiguous; no request sent." >&2
    break
  fi
  echo "GO! Requesting mission start..."
  if ! response=$(timeout 15s ros2 service call /mission/start std_srvs/srv/Trigger "{}"); then
    echo "START response unknown. Check /mission/status before further action." >&2
    break
  fi
  echo "$response"
  [[ "$response" == *"success=False"* ]] || break
  echo "START rejected. Check ALT_HOLD, arming and fresh telemetry before retrying."
done

# Keep MAVROS and FSM alive for monitoring and operator recovery.
wait "$launch_pid"
