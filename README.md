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
The robot holds depth and heading while traversing both legs. TURN_180 first
commands a clockwise intermediate heading before the final 180-degree heading,
so that the direction is not ambiguous. FINISH commands zero surge but does not
provide XY position hold.

Both profiles default to a 30-second active mission deadline from accepted START,
with eight seconds of surge per leg. Dive and turn are sensor-driven, not timed;
if they take too long, the FSM enters EMERGENCY rather than continuing past the
deadline. The deadline is checked at the 20 Hz control loop (not a hard real-time
guarantee). FINISH retains depth/heading hold pending operator recovery.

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

The checked-in `mission.yaml` configuration is **for Qualification SITL only**.
`depth_setpoint_offset_m: -0.18` is an empirical correction for the observed
difference between the ArduSub EKF-origin altitude setpoint and home-relative
telemetry. Do not assume this offset transfers to physical hardware.

## Physical vehicle (NUC + Navigator)

Hardware launch is separate from simulation. Check and calibrate
`src/banyu_submission/config/hardware.yaml` before deployment. Its depth offset
is initially zero; this is a placeholder, not a verified hardware calibration.
The configuration contains example mission values and must be checked against
pool dimensions and safe operating limits.

Open the vehicle-side MAVLink endpoint, confirm its address/port, and run on
the NUC (substitute the actual MAVROS URL for the shell variable):

```bash
bash scripts/run_hardware.sh "$FCU_URL"
```

The wrapper defaults to ROS domain 79 and localhost ROS discovery. MAVROS
connects through the explicitly supplied endpoint; it does not start SITL.
A telemetry-only preflight checks that the FCU is disarmed, there is one
connected MAVROS state publisher, depth stream 33 is near 10 Hz, and IMU/depth
and heartbeat are continuously fresh. Only a passing preflight launches FSM.

No automatic mode change or arming is performed. After preflight passes and
physical safety checks and calibration are complete, use the operator's GCS to
select ALT_HOLD and arm, with no competing joystick or command publisher.
The hardware wrapper then prompts in the same terminal:

```text
Type START and press Enter to start the 3-second countdown: START
Countdown (press any key to cancel):
3...
2...
1...
GO! Requesting mission start...
```

Only exact uppercase START confirms the request. Any key during the countdown
cancels it and returns to the prompt. The wrapper checks that exactly one START
service is available, then makes a single request; ROS discovery and service
latency may delay the actual mission start beyond the displayed countdown.
The 30-second mission timer begins when the FSM accepts START, not during the
countdown. A rejected request can be retried after another confirmation.
The wrapper requires an interactive terminal, and keeps MAVROS and the mission
node running after START and FINISH for operator recovery.

For optional live monitoring in a separate NUC terminal:

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=79
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /mission/status --field data
```

The direct ROS start service is still available to other clients, but bypasses
the terminal countdown; do not use it if the countdown is needed.

Abort with `ros2 service call /mission/abort std_srvs/srv/Trigger "{}"`.
Abort requests neutral translation; it is not an automatic disarm or surfacing
procedure. Use the verified GCS recovery / disarm and physical emergency
procedure, including on loss of communication. FINISH retains depth and
heading hold until operator recovery. Do not rely on stopping the ROS launch
as the sole emergency procedure.

### Mission status

`/mission/state` remains the existing machine-readable state name.
`/mission/status` publishes operator-readable status around twice per second.
Example during a timed leg:

```text
CURRENT: FORWARD_OUTBOUND | surge 30.0% | elapsed 3.0/8.0 s | remaining 5.0 s | NEXT: TURN_180 | mission remaining 22.0 s
```

DIVE and TURN_180 report measured depth / heading error and timeout remaining,
not a time-based completion prediction. The status reports commanded surge,
not measured vehicle speed or thrust.

Hardware launch and preflight have not been tested against a physical Navigator.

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

The shell wrapper runs the integration checks in `tests/test_mission.py`.
The harness waits for fresh telemetry, confirms ALT_HOLD and arming, checks the
complete FSM sequence, measures depth and heading errors against ground truth,
reports XY return error, and verifies an explicit abort after FINISH. It then
disarms and cleans up the launched simulator processes.

Evidence is saved under `logs/` (not committed). See the validation report in
`docs/SITL_VALIDATION.md` for measured results.

## Script entry points

| Command | Purpose |
| --- | --- |
| `bash scripts/run_hardware.sh "$FCU_URL"` | Launch the physical vehicle stack; type START for a 3-second countdown |
| `bash scripts/sim.sh` | Launch Qualification Gazebo + ArduSub SITL + MAVROS only |
| `bash scripts/test.sh` | Launch the isolated simulation and automatically verify the FSM |

`preflight.py` and `configure_depth_stream.py` are hardware telemetry helpers.
The test programs live under `tests/`; use the shell test wrapper for isolation.

## Formatting

```bash
clang-format -i src/banyu_submission/src/mission_controller.cpp
ruff format scripts/*.py tests/*.py src/banyu_submission/launch/*.py
```

## Safety and limitations

SITL evidence is not hardware validation. Verify depth reference, sensor
freshness, autopilot failsafes and emergency recovery before wet testing.
An open-loop horizontal mission cannot guarantee an exact return to the start.
