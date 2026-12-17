"""Run the submission mission against local Gazebo + ArduSub SITL only."""

import csv
import math
import time
from pathlib import Path

import rclpy
import yaml
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, MessageInterval, SetMode
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

EXPECTED_STATES = ["DIVE", "FORWARD_OUTBOUND", "TURN_180", "FORWARD_RETURN", "FINISH"]


class MissionTest:
    def __init__(self):
        self.node = rclpy.create_node("submission_sitl_test")
        with Path("src/banyu_submission/config/mission.yaml").open() as config:
            self.config = yaml.safe_load(config)["mission_controller"][
                "ros__parameters"
            ]
        self.samples = {}
        self.received = {}
        self.progress_samples = []
        topics = [
            (State, "/mavros/state", "fcu"),
            (String, "/mission/state", "phase"),
            (String, "/mission/status", "progress"),
            (Odometry, "/sim/ground_truth/bluerov2_heavy/odometry", "truth"),
            (Float64, "/mavros/global_position/rel_alt", "depth"),
            (Imu, "/mavros/imu/data", "imu"),
        ]
        self.subscriptions = [
            self.node.create_subscription(
                kind,
                topic,
                lambda msg, k=key: self.record(k, msg),
                qos_profile_sensor_data,
            )
            for kind, topic, key in topics
        ]

    def record(self, key, message):
        if key == "progress":
            self.progress_samples.append(message.data)
        self.samples[key] = message
        self.received[key] = time.monotonic()

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=0.05)

    def wait(self, predicate, seconds, description):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.spin()
            if predicate():
                return
        raise RuntimeError(f"Timeout: {description}")

    def call(self, service, topic, request):
        client = self.node.create_client(service, topic)
        try:
            self.wait(client.service_is_ready, 15, topic)
            future = client.call_async(request)
            self.wait(future.done, 15, topic)
            response = future.result()
            print(topic, response, flush=True)
            return response
        finally:
            self.node.destroy_client(client)

    def fresh(self, key, limit=1.0):
        return key in self.received and time.monotonic() - self.received[key] < limit

    def prepare(self):
        self.wait(
            lambda: (
                all(k in self.samples for k in ("fcu", "truth", "phase"))
                and self.samples["fcu"].connected
            ),
            60,
            "SITL connection and ground truth",
        )
        assert not self.samples["fcu"].armed, "Expected disarmed SITL"
        assert self.call(
            MessageInterval,
            "/mavros/set_message_interval",
            MessageInterval.Request(message_id=33, message_rate=10.0),
        ).success
        self.wait(
            lambda: self.fresh("imu") and self.fresh("depth"), 30, "IMU and depth"
        )
        # SET_MODE acknowledgement only confirms transmission, not acceptance.
        deadline = time.monotonic() + 45
        while self.samples["fcu"].mode != "ALT_HOLD":
            if time.monotonic() > deadline:
                raise RuntimeError("ArduSub did not enter ALT_HOLD")
            self.call(
                SetMode, "/mavros/set_mode", SetMode.Request(custom_mode="ALT_HOLD")
            )
            until = time.monotonic() + 2
            while time.monotonic() < until:
                self.spin()
                if self.samples["fcu"].mode == "ALT_HOLD":
                    break
        # Wait for battery monitoring and EKF to finish initializing.
        # Arming checks remain enabled; never use force-arm.
        deadline = time.monotonic() + 35
        while not self.samples["fcu"].armed:
            if time.monotonic() > deadline:
                raise RuntimeError("ArduSub pre-arm checks did not pass")
            until = time.monotonic() + 3
            while time.monotonic() < until:
                self.spin()
            response = self.call(
                CommandBool, "/mavros/cmd/arming", CommandBool.Request(value=True)
            )
            if response.success:
                break
        self.wait(
            lambda: (
                self.samples["fcu"].armed and self.fresh("imu") and self.fresh("depth")
            ),
            20,
            "armed vehicle with fresh telemetry",
        )

    def pose(self):
        p = self.samples["truth"].pose.pose
        q = p.orientation
        yaw = math.degrees(
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        )
        return p.position.x, p.position.y, p.position.z, yaw

    def run(self):
        self.prepare()
        initial = self.pose()
        initial_altitude = self.samples["depth"].data
        start_requested = time.monotonic()
        assert self.call(Trigger, "/mission/start", Trigger.Request()).success
        seen = []
        phase_start = {}
        turn_rotation = 0.0
        last_turn_yaw = None
        t0 = time.monotonic()
        with Path("logs/trajectory.csv").open("w") as output:
            writer = csv.writer(output)
            writer.writerow(["t", "phase", "x", "y", "z", "yaw_deg", "rel_alt"])
            while time.monotonic() - t0 < 135:
                self.spin()
                phase = self.samples["phase"].data
                if not self.fresh("truth", 2):
                    raise RuntimeError("Ground truth became stale")
                pose = self.pose()
                writer.writerow(
                    [time.monotonic() - t0, phase, *pose, self.samples["depth"].data]
                )
                output.flush()
                if phase == "TURN_180" or (
                    phase == "FORWARD_RETURN" and last_turn_yaw is not None
                ):
                    if last_turn_yaw is not None:
                        turn_rotation += math.remainder(pose[3] - last_turn_yaw, 360)
                    last_turn_yaw = pose[3] if phase == "TURN_180" else None
                if phase != "IDLE" and (not seen or phase != seen[-1]):
                    seen.append(phase)
                    phase_start[phase] = pose
                    print("PHASE", phase, pose, flush=True)
                if phase in ("FINISH", "EMERGENCY"):
                    break
        elapsed = time.monotonic() - start_requested
        assert seen == EXPECTED_STATES, f"Unexpected state sequence: {seen}"
        print(f"MISSION_ELAPSED_S={elapsed:.3f} SIGNED_TURN_DEG={turn_rotation:.3f}")
        assert elapsed <= self.config["mission_timeout_s"], "Mission exceeded deadline"
        assert abs(turn_rotation + 180) <= self.config["heading_tolerance_deg"], (
            "Expected clockwise turn of 180 degrees"
        )
        # FINISH sends zero surge. Allow hydrodynamic coast-down before measuring
        # the final position. This never feeds back to the mission controller.
        finish_pose = self.pose()
        until = time.monotonic() + 5
        while time.monotonic() < until:
            self.spin()
            assert self.samples["phase"].data == "FINISH"
            assert self.samples["fcu"].armed
            if not self.fresh("truth", 2):
                raise RuntimeError("Stale ground truth during finish hold")
        end = self.pose()
        print("FINISH_SETTLED", end, flush=True)
        print(
            f"FINISH_TRANSITION_ERROR_M={math.hypot(finish_pose[0] - initial[0], finish_pose[1] - initial[1]):.3f}"
        )
        turn = phase_start["FORWARD_RETURN"]
        dive = phase_start["FORWARD_OUTBOUND"]
        depth_error = abs((initial[2] - dive[2]) - self.config["depth_m"])
        turn_error = abs(180 - abs(math.remainder(turn[3] - initial[3], 360)))
        return_error = math.hypot(end[0] - initial[0], end[1] - initial[1])
        outbound = math.hypot(
            phase_start["TURN_180"][0] - dive[0], phase_start["TURN_180"][1] - dive[1]
        )
        print(
            f"METRICS depth_error_m={depth_error:.3f} turn_error_deg={turn_error:.3f} "
            f"outbound_distance_m={outbound:.3f} return_error_m={return_error:.3f} "
            f"native_depth_change_m={initial_altitude - self.samples['depth'].data:.3f}"
        )
        assert depth_error <= self.config["depth_tolerance_m"], (
            "Ground-truth dive accuracy"
        )
        assert turn_error <= self.config["heading_tolerance_deg"], (
            "Ground-truth turn accuracy"
        )
        assert outbound > 0.1, "No meaningful outbound motion"
        print("PASS: full FSM sequence, dive and turn tolerances")
        for current, upcoming in zip(EXPECTED_STATES[:-1], EXPECTED_STATES[1:]):
            matches = [
                line
                for line in self.progress_samples
                if line.startswith(f"CURRENT: {current} |")
                and f"NEXT: {upcoming}" in line
            ]
            assert matches, f"Missing mission status for {current}"
            print("STATUS", matches[0], flush=True)
            if current in ("FORWARD_OUTBOUND", "FORWARD_RETURN"):
                remaining = [
                    float(line.split("remaining ")[1].split(" s")[0])
                    for line in matches
                ]
                assert len(remaining) > 1 and remaining[0] > remaining[-1]
                print("STATUS", matches[-1], flush=True)
        assert any(
            line.startswith("CURRENT: FINISH |") for line in self.progress_samples
        )
        print("PASS: live mission status, next state and surge countdown")
        # Position accuracy is reported separately: this is open-loop surge.
        assert self.call(Trigger, "/mission/abort", Trigger.Request()).success
        self.wait(
            lambda: self.samples["phase"].data == "EMERGENCY", 3, "abort transition"
        )
        print("PASS: explicit abort transition")

    def cleanup(self):
        if self.samples.get("fcu") and self.samples["fcu"].armed:
            try:
                self.call(Trigger, "/mission/abort", Trigger.Request())
            finally:
                self.call(
                    CommandBool, "/mavros/cmd/arming", CommandBool.Request(value=False)
                )
                self.wait(
                    lambda: not self.samples["fcu"].armed, 10, "disarm confirmation"
                )
        self.node.destroy_node()


def main():
    rclpy.init()
    test = MissionTest()
    try:
        test.run()
    finally:
        test.cleanup()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
