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
