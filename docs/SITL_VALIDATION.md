# SITL validation — 2026-12-17

Environment: Hanoman, ROS 2 Jazzy, MAVROS, Gazebo Harmonic,
SAUVC Qualification world, eight-thruster BlueROV2 Heavy, ArduSub SITL.

## Findings and corrections

- Previous failed runs left multiple Gazebo servers, ROS bridges and an old FSM
  running on the same domain. Removed only the submission-owned processes.
- Isolated testing with unique Gazebo partition, local DDS discovery, process
  groups and bounded cleanup.
- Waited for actual ALT_HOLD confirmation and successful normal pre-arm checks.
  No safety checks or failsafes were disabled.
- Native depth command uses EKF-origin altitude while the measured telemetry is
  home-relative. A provisional SITL-only offset of -0.18 m compensated the
  observed steady-state depth discrepancy. This requires recalibration for
  other environments and hardware.
- Added explicit readiness/timeout diagnostics, clearer C++ identifiers and
  named MAVROS mask constants. Python formatted with Ruff.

## Measured results

| Measurement | First complete run | Repeat run |
|---|---:|---:|
| Full FSM sequence | PASS | PASS |
| Ground-truth dive error (m) | 0.056 | 0.015 |
| Ground-truth 180-degree turn error (deg) | 1.411 | 1.383 |
| Outbound travel (m) | 5.841 | 5.849 |
| XY error at FINISH transition (m) | 0.714 | 0.684 |
| XY error after five-second coast-down (m) | Not measured | 0.268 |
| Native depth change (m) | 1.040 | 0.999 |

State sequence: DIVE -> FORWARD_OUTBOUND -> TURN_180 -> FORWARD_RETURN -> FINISH.
Repeat mission reached FINISH after approximately 29.85 s, maintained FINISH
for five seconds, passed explicit abort transition and normal disarm.
The dive and heading tolerances were 0.1 m and 3 degrees, respectively.
The XY return distance is a measurement, not an official competition acceptance
threshold. Ground truth is never used as a controller input.

Successful repeat output:

```text
FINISH_TRANSITION_ERROR_M=0.684
METRICS depth_error_m=0.015 turn_error_deg=1.383 outbound_distance_m=5.849 return_error_m=0.268 native_depth_change_m=0.999
PASS: full FSM sequence, dive and turn tolerances
PASS: explicit abort transition
/mavros/cmd/arming ... (success=True, result=0)
```

Build, ClangFormat, Ruff, Python syntax checks and git diff whitespace checks
passed. Raw CSV and logs are retained locally in the workspace logs directory,
not published.

## Limits

Only two completed runs of the nominal submission sequence in Qualification
SITL have been observed; the repeat also verified post-FINISH abort. A
mid-mission abort matrix, connection loss, sensor failure and physical-pool
testing remain unverified. No claim of hardware readiness or exact XY
return is made.

## Hardware launch and live status update

Build and hardware launch argument discovery passed. A mock ROS FCU test
verified preflight accepts a disarmed FCU streaming valid telemetry at 10 Hz,
and rejects an already armed FCU. No physical Navigator was connected.

Two additional Qualification SITL runs after adding the status publisher
completed the full sequence. The final run verified the published CURRENT and
NEXT labels and decreasing countdown on both timed surge legs. Measured
depth error 0.015 m, heading turn error 1.401 degrees, outbound travel 5.799 m,
XY error at FINISH 0.668 m and after five seconds coast-down 0.258 m.
Explicit abort and normal disarm also passed. The hardware launch itself has
not been exercised end-to-end against a real vehicle.

Example actual status output:

```text
CURRENT: FORWARD_OUTBOUND | surge 30.0% | elapsed 0.0/10.0 s | remaining 10.0 s | NEXT: TURN_180
CURRENT: FORWARD_OUTBOUND | surge 30.0% | elapsed 10.0/10.0 s | remaining 0.0 s | NEXT: TURN_180
CURRENT: TURN_180 | rotate 180 deg | heading error 180.0 deg | timeout remaining 40.0 s | NEXT: FORWARD_RETURN
```

## Behavior-preserving FSM refactor

Compared with commit `296e8d1`, both timed surge states share one `forward()`
helper, depth and heading calculations are reused by control and status, and
neutral-only commands are explicit. No YAML, ROS interfaces, command fields,
control frequency, safety thresholds or state transitions were changed.
The state switch is shorter; explicit helpers and names make the complete file
slightly longer. No additional node or package was introduced.

Regression on the same Qualification world and BlueROV2 Heavy:

| Measurement | Previous run | Refactored run |
|---|---:|---:|
| Full FSM sequence | PASS | PASS |
| Ground-truth dive error (m) | 0.015 | 0.015 |
| Ground-truth turn error (deg) | 1.401 | 1.403 |
| Outbound travel (m) | 5.799 | 5.881 |
| XY error at FINISH (m) | 0.668 | 0.704 |
| XY error after five-second coast-down (m) | 0.258 | 0.261 |

Both depth and turn meet the unchanged 0.1 m / 3 degree acceptance limits.
XY return error is observational only. Build, clang-format, mock hardware
preflight (disarmed accepted, armed rejected), hardware launch argument
inspection, status countdown, post-FINISH abort and normal disarm all passed.
The E2E script exited with code 0. No physical hardware or new fault-injection
scenarios were tested in this regression.

## 30-second clockwise mission profile

Both hardware and SITL profiles now use an eight-second outbound surge,
eight-second return surge, 30-second active mission deadline, and 15-second
per-state timeout for dive/turn. Surge power, depth target, settling duration,
and tolerances are unchanged. The TURN_180 state first commands a clockwise
90-degree heading and switches to the final target after measured clockwise
rotation of at least 45 degrees. ArduSub continues to control depth and heading.
The E2E test checks accumulated signed ground-truth yaw and START-to-FINISH time.

Qualification SITL results (exit code 0):

| Measurement | Result |
|---|---:|
| START request to FINISH | 25.891 s |
| Time margin to 30 seconds | 4.109 s |
| Signed turn (ENU yaw) | -181.446 degrees (clockwise) |
| Ground-truth dive error | 0.015 m |
| Ground-truth final heading error | 1.393 degrees |
| Outbound travel | 4.677 m |
| XY error at FINISH | 0.687 m |
| XY error after five-second coast-down | 0.233 m |

Complete sequence, both countdowns, next-state labels, post-FINISH abort,
and normal disarm passed. The deadline is evaluated at 20 Hz, not as a hard
real-time guarantee; timeout enters EMERGENCY and requests neutral motion.
FINISH retains native depth/heading hold and requires operator recovery.
The physical profile is unvalidated; deadline fault injection was not part of
this nominal test.

## Script organization regression

Moved the integration test to `tests/test_mission.py` while preserving
`bash scripts/test.sh`. Simplified preflight predicates and retained only the
latest FCU state in the depth-stream helper. All safety checks, mission
parameters, ROS interfaces, launch arguments and FSM code were retained.
Shell/Python syntax checks, build, and mock hardware preflight passed.
Qualification SITL completed in 25.799 s with a signed turn of -181.428 degrees,
depth error 0.015 m, heading error 1.384 degrees, outbound 4.643 m and return
error 0.224 m after coast-down. Status, abort, disarm and cleanup passed;
the test exited with code 0. No physical robot was tested.

## Interactive hardware start countdown

The hardware shell wrapper now waits for the preflight-gated START service,
requires exact uppercase START on an interactive terminal, displays a cancellable
3-second countdown and calls the existing service once. Manual mode selection
and arming remain required; the FSM and its 30-second mission deadline are unchanged.
Tested the actual wrapper in a pseudo-terminal on isolated ROS domain 91 with
an injected fake launch process and a real ROS Trigger service (no physical FCU).
Invalid confirmation and countdown cancellation sent zero requests; successful
confirmation sent exactly one request after 4.633 seconds including discovery
and service startup latency. Shell syntax check passed. Physical hardware and
end-to-end hardware launch remain unverified.
