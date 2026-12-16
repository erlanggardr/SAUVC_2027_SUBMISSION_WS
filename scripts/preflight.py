#!/usr/bin/env python3
"""Verify telemetry from a disarmed FCU; never arm or request motion."""

import math
import time

import rclpy
from mavros_msgs.msg import State
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64

from configure_depth_stream import configure_depth_stream


def main():
    rclpy.init()
    node = rclpy.create_node("submission_preflight")
    samples = {}
    received = {}

    def record(key, message):
        samples[key] = message
        received[key] = time.monotonic()

    topics = [
        (State, "/mavros/state", "state"),
        (Imu, "/mavros/imu/data", "imu"),
        (Float64, "/mavros/global_position/rel_alt", "depth"),
    ]
    subscriptions = [
        node.create_subscription(
            kind, topic, lambda msg, k=key: record(k, msg), qos_profile_sensor_data
        )
        for kind, topic, key in topics
    ]

    def wait(condition, timeout, reason):
        deadline = time.monotonic() + timeout
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            state = samples.get("state")
            if state is not None and state.armed:
                raise RuntimeError("Preflight requires a disarmed vehicle")
            if condition():
                return
            if time.monotonic() >= deadline:
                raise TimeoutError(reason)
        raise RuntimeError("ROS shutdown")

    def fresh(key, maximum_age):
        return key in received and time.monotonic() - received[key] < maximum_age

    def telemetry_ready():
        if not all(
            fresh(key, age)
            for key, age in (("state", 3.0), ("imu", 1.0), ("depth", 1.0))
        ):
            return False
        if not samples["state"].connected or samples["state"].armed:
            return False
        if node.count_publishers("/mavros/state") != 1:
            return False
        imu = samples["imu"]
        q = imu.orientation
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        return (
            imu.orientation_covariance[0] != -1
            and math.isfinite(norm)
            and 0.9 <= norm <= 1.1
            and math.isfinite(samples["depth"].data)
        )

    try:
        wait(
            lambda: (
                fresh("state", 3.0)
                and samples["state"].connected
                and node.count_publishers("/mavros/state") == 1
            ),
            40,
            "No unique connected MAVROS state publisher",
        )
        configure_depth_stream(node, "/mavros", wait, time.monotonic_ns)
        # Require continuously fresh, finite data rather than a single sample.
        stable_since = None

        def stable():
            nonlocal stable_since
            if not telemetry_ready():
                stable_since = None
                return False
            if stable_since is None:
                stable_since = time.monotonic()
            return time.monotonic() - stable_since >= 2.0

        wait(stable, 30, "IMU/depth/heartbeat not continuously valid")
        node.get_logger().info(
            "PREFLIGHT PASS: telemetry only; vehicle disarmed. "
            "Verify physical sensors, depth reference, failsafes and pool clearance "
            "before selecting ALT_HOLD, arming and starting the mission."
        )
        return 0
    except (RuntimeError, TimeoutError) as exc:
        node.get_logger().error(f"PREFLIGHT FAIL: {exc}")
        return 1
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
