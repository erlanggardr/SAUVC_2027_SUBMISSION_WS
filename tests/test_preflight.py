"""Exercise preflight against fake ROS telemetry, never a physical FCU."""

import os
import subprocess
import time

import rclpy
from mavros_msgs.msg import State
from mavros_msgs.srv import MessageInterval
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64


def run_case(armed):
    node = rclpy.create_node("fake_fcu")
    state_pub = node.create_publisher(State, "/mavros/state", 10)
    imu_pub = node.create_publisher(Imu, "/mavros/imu/data", 10)
    depth_pub = node.create_publisher(Float64, "/mavros/global_position/rel_alt", 10)

    def interval(request, response):
        response.success = request.message_id == 33 and request.message_rate == 10.0
        return response

    service = node.create_service(
        MessageInterval, "/mavros/set_message_interval", interval
    )

    def publish():
        state_pub.publish(State(connected=True, armed=armed, mode="ALT_HOLD"))
        imu = Imu()
        imu.orientation.w = 1.0
        imu_pub.publish(imu)
        depth_pub.publish(Float64(data=-0.1))

    timer = node.create_timer(0.1, publish)
    process = subprocess.Popen(
        ["ros2", "run", "banyu_submission", "preflight.py"],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        env=os.environ.copy(),
    )
    try:
        deadline = time.monotonic() + 25
        while process.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if process.poll() is None:
            raise TimeoutError("Preflight test timed out")
        output, _ = process.communicate()
        print(output)
        assert (process.returncode == 0) == (not armed), output
        print(f"PASS: fake FCU armed={armed}")
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5)
        node.destroy_timer(timer)
        node.destroy_service(service)
        node.destroy_node()


def main():
    # Must be invoked on an isolated ROS domain with no real vehicle.
    if os.environ.get("ROS_DOMAIN_ID") != "89":
        raise RuntimeError("Run only on isolated test domain 89")
    rclpy.init()
    try:
        run_case(False)
        run_case(True)
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
