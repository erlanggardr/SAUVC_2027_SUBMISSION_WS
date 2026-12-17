#!/usr/bin/env python3
"""Configure only the native ArduSub depth message stream; never arm or send motion."""

import argparse
import math
import time

from mavros_msgs.msg import State
from mavros_msgs.srv import MessageInterval
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64


def configure_depth_stream(node, namespace, wait, clock_ns, rate=10.0):
    """Request message 33 while disarmed, then verify actual received cadence."""
    ns = "/" + namespace.strip("/")
    state = None
    samples = []

    def record_state(message):
        nonlocal state
        state = message

    state_sub = node.create_subscription(
        State, ns + "/state", record_state, qos_profile_sensor_data
    )
    depth_sub = node.create_subscription(
        Float64,
        ns + "/global_position/rel_alt",
        lambda m: samples.append(clock_ns()) if math.isfinite(m.data) else None,
        qos_profile_sensor_data,
    )
    client = node.create_client(MessageInterval, ns + "/set_message_interval")
    try:
        wait(
            lambda: client.service_is_ready() and state is not None and state.connected,
            40,
            "native depth interval service or FCU unavailable",
        )
        if state.armed:
            raise RuntimeError("Configure native depth stream before arming")
        future = client.call_async(
            MessageInterval.Request(message_id=33, message_rate=rate)
        )
        wait(future.done, 15, "native depth interval request timeout")
        if not future.result().success:
            raise RuntimeError("ArduSub rejected message interval request")
        samples.clear()
        wait(
            lambda: samples and samples[-1] - samples[0] >= 2_500_000_000,
            40,
            "depth cadence verification timeout",
        )
        elapsed = (samples[-1] - samples[0]) / 1e9
        observed = (len(samples) - 1) / elapsed
        if not 0.8 * rate <= observed <= 1.3 * rate:
            raise RuntimeError(
                f"native depth stream {observed:.2f} Hz, requested {rate:.2f} Hz"
            )
        print(
            f"DEPTH_STREAM_VERIFIED id=33 requested_hz={rate:.2f} observed_hz={observed:.2f} samples={len(samples)} span_s={elapsed:.3f}",
            flush=True,
        )
        return observed
    finally:
        node.destroy_client(client)
        node.destroy_subscription(depth_sub)
        node.destroy_subscription(state_sub)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mavros-namespace", default="/mavros")
    parser.add_argument(
        "--rate-hz", type=float, default=10.0, choices=(5.0, 10.0, 20.0)
    )
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("configure_depth_stream")

    def wait(condition, timeout, reason):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not condition():
            if time.monotonic() >= deadline:
                raise TimeoutError(reason)
            rclpy.spin_once(node, timeout_sec=0.05)
        if not rclpy.ok():
            raise RuntimeError("ROS shutdown during depth setup")

    try:
        configure_depth_stream(
            node, args.mavros_namespace, wait, time.monotonic_ns, args.rate_hz
        )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
