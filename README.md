# SAUVC 2027 Submission Workspace

Minimal ROS 2 Jazzy C++ mission FSM for the SAUVC video submission, using
MAVROS and the native ArduSub ALT_HOLD controllers.

```text
IDLE -> DIVE -> FORWARD_OUTBOUND -> TURN_180 -> FORWARD_RETURN -> FINISH
          Any active state can enter EMERGENCY on a fault or abort.
```

## Architecture

- FSM: mission sequencing, telemetry validation, heading/depth targets and timers.
- MAVROS: MAVLink transport.
- ArduSub: depth/attitude control and thruster mixing.
- Gazebo ground truth: test measurement only, never a control input.

DIVE and TURN_180 are feedback-driven; only surge legs use elapsed time.
The robot holds depth and heading while traversing both legs. FINISH commands
zero surge but does not provide XY position hold.

## Build

Install ROS 2 Jazzy and MAVROS (including GeographicLib datasets), then:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Configuration

Edit `src/banyu_submission/config/mission.yaml`. Depth is relative to the
mission start, in meters, and heading tolerance is in degrees. Surge power is
a normalized manual demand, not meters per second or measured thruster force.

The checked-in configuration is **for Qualification SITL only**.
`depth_setpoint_offset_m: -0.18` is an empirical correction for the observed
difference between the ArduSub EKF-origin altitude setpoint and home-relative
telemetry. Do not assume this offset transfers to physical hardware.

## Simulation and E2E test

The current simulation wrapper reuses the installed SAUVC competition simulation
at `~/Desktop/SAUVC_2027_ROS2WS`, ArduPilot at `~/ardupilot`, and
`ardupilot_gazebo` at `~/ardupilot_gazebo`. It runs BlueROV2 Heavy in the
Qualification world without a GUI. ROS domain 78 and a unique Gazebo partition
isolate tests. The test refuses occupied SITL ports. Keep the real vehicle
disconnected: the harness arms the simulated FCU.

```bash
bash scripts/test.sh
```

The harness waits for fresh telemetry, confirms ALT_HOLD and arming, checks the
complete FSM sequence, measures depth and heading errors against ground truth,
reports XY return error, and verifies an explicit abort after FINISH. It then
disarms and cleans up the launched simulator processes.

Evidence is saved under `logs/` (not committed). See the validation report in
`docs/SITL_VALIDATION.md` for measured results.

## Formatting

```bash
clang-format -i src/banyu_submission/src/mission_controller.cpp
ruff format scripts/*.py src/banyu_submission/launch/*.py
```

## Safety and limitations

SITL evidence is not hardware validation. Verify depth reference, sensor
freshness, autopilot failsafes and emergency recovery before wet testing.
An open-loop horizontal mission cannot guarantee an exact return to the start.
