"""Live ROS 2 Jazzy (rclpy) pub/sub & service integration tests.

Automatically skipped on local macOS without rclpy; executed inside the ROS 2 Jazzy Docker container.
"""

from __future__ import annotations

import json
import math
import time

import pytest

from fleet_guard.safety_guard.ros2_node import ROS2_AVAILABLE, FleetSafetyGuardNode
from fleet_guard.sim_warehouse.ros2_bridge import WarehouseROS2Bridge
from fleet_guard.sim_warehouse.simulator import WarehouseSimulator

pytestmark = pytest.mark.skipif(not ROS2_AVAILABLE, reason="Requires ROS 2 (rclpy) environment")


def test_ros2_safety_guard_and_warehouse_bridge_pubsub() -> None:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import Image as RosImage
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    rclpy.init()
    sim = WarehouseSimulator(enable_renderer=True)
    sim.refresh_all_cameras()
    bridge = WarehouseROS2Bridge(sim)
    guard_node = FleetSafetyGuardNode()
    probe = Node("test_ros2_probe")

    received: dict[str, list] = {
        "odom": [],
        "scan": [],
        "camera": [],
        "cmd_vel": [],
        "events": [],
    }
    probe.create_subscription(Odometry, "/amr_01/odom", lambda m: received["odom"].append(m), 10)
    probe.create_subscription(LaserScan, "/amr_01/scan", lambda m: received["scan"].append(m), 10)
    probe.create_subscription(RosImage, "/amr_01/camera/image_raw", lambda m: received["camera"].append(m), 5)
    probe.create_subscription(Twist, "/amr_01/cmd_vel", lambda m: received["cmd_vel"].append(m), 10)
    probe.create_subscription(String, "/fleet/safety_events", lambda m: received["events"].append(m), 10)

    raw_pub = probe.create_publisher(Twist, "/amr_01/cmd_vel_raw", 10)
    scan_pub = probe.create_publisher(LaserScan, "/amr_01/scan", 10)
    estop_cli = probe.create_client(SetBool, "/fleet/emergency_stop")

    executor = SingleThreadedExecutor()
    for n in (bridge, guard_node, probe):
        executor.add_node(n)

    def spin_for(sec: float) -> None:
        end = time.monotonic() + sec
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.05)

    try:
        # 1) Verify WarehouseROS2Bridge publishes odom, scan, and rgb8 3D camera frames
        spin_for(0.8)
        assert len(received["odom"]) >= 1
        assert len(received["scan"]) >= 1
        assert len(received["camera"]) >= 1
        assert received["camera"][-1].encoding == "rgb8"
        assert received["camera"][-1].width == 320 and received["camera"][-1].height == 240

        # 2) Verify kinematic speed clamping: raw linear.x=2.5 -> safe cmd_vel=0.8
        cmd = Twist()
        cmd.linear.x = 2.5
        raw_pub.publish(cmd)
        spin_for(0.25)
        assert len(received["cmd_vel"]) >= 1
        assert abs(received["cmd_vel"][-1].linear.x - 0.8) < 1e-6

        # 3) Remove bridge timer so injected close obstacle scan (0.45m < 0.95m) is not overwritten
        executor.remove_node(bridge)
        close_scan = LaserScan()
        close_scan.angle_min = -math.pi
        close_scan.angle_max = math.pi
        close_scan.angle_increment = (2.0 * math.pi) / 36
        close_scan.ranges = [0.45] * 36
        scan_pub.publish(close_scan)
        spin_for(0.15)
        received["cmd_vel"].clear()
        raw_pub.publish(cmd)
        spin_for(0.25)
        assert len(received["cmd_vel"]) >= 1
        assert received["cmd_vel"][-1].linear.x == 0.0
        assert any(
            json.loads(e.data)["code"] == "VIOLATION_COLLISION_RISK" for e in received["events"]
        )

        # 4) Verify /fleet/emergency_stop SetBool service engages E-STOP
        assert estop_cli.wait_for_service(timeout_sec=2.0)
        fut = estop_cli.call_async(SetBool.Request(data=True))
        spin_for(0.3)
        assert fut.done() and fut.result().success is True
        assert any(
            json.loads(e.data)["code"] == "VIOLATION_ESTOP_ACTIVE" for e in received["events"]
        )
    finally:
        for n in (guard_node, probe):
            executor.remove_node(n)
            n.destroy_node()
        bridge.destroy_node()
        sim.close()
        rclpy.shutdown()
