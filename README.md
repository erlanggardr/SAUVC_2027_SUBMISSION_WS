# SAUVC 2027 Submission Workspace

Experimental ROS 2 Jazzy C++ FSM for an ArduSub-first AUV submission mission.

Mission: DIVE -> FORWARD_OUTBOUND -> TURN_180 -> FORWARD_RETURN -> FINISH.
Depth and heading use native ArduSub ALT_HOLD setpoints; horizontal surge is timed open-loop. Exact return to the starting point is not guaranteed.

## Build

Install ROS 2 Jazzy and MAVROS, then run:

    source /opt/ros/jazzy/setup.bash
    colcon build --symlink-install
    source install/setup.bash

Mission parameters are in src/banyu_submission/config/mission.yaml.

## Simulation

The scripts currently require an installed SAUVC_2027_ROS2WS at ~/Desktop/SAUVC_2027_ROS2WS, ArduPilot SITL at ~/ardupilot, and ardupilot_gazebo at ~/ardupilot_gazebo. They use the Qualification world and ROS_DOMAIN_ID=77.

    bash scripts/test.sh

## Validation status

Experimental, not ready for hardware deployment. Build, simulator connection, ALT_HOLD and arming have passed. End-to-end mission has not passed: the latest run entered DIVE then EMERGENCY during initialization. Native depth and heading behavior and return accuracy remain unverified. Do not disable safety checks to bypass this failure.
