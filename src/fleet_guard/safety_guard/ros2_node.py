"""ROS 2 Jazzy (rclpy) safety supervisor node wrapping SafetyGuard.

Subscribes per robot to:
  - /<robot_id>/scan        (sensor_msgs/LaserScan)
  - /<robot_id>/cmd_vel_raw (geometry_msgs/Twist)

Publishes per robot to:
  - /<robot_id>/cmd_vel     (geometry_msgs/Twist, safely clamped at 20 Hz)
  - /fleet/safety_events    (std_msgs/String, JSON event stream)

Provides service:
  - /fleet/emergency_stop   (std_srvs/SetBool)
"""

from __future__ import annotations

import json
import math
from typing import Any

from fleet_guard.models import SafetyCode
from fleet_guard.safety_guard.core import SafetyGuard

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    ROS2_AVAILABLE = True
except ImportError:  # pragma: no cover - local macOS without ROS 2 installed
    ROS2_AVAILABLE = False
    Node = object  # type: ignore[assignment,misc]


def extract_front_min_distance(
    ranges: list[float], angle_min: float, angle_increment: float, half_fov_rad: float = 0.61
) -> float:
    """Return minimum finite LiDAR distance within [-half_fov_rad, +half_fov_rad]."""
    best = 6.0
    for idx, dist in enumerate(ranges):
        if not math.isfinite(dist) or dist <= 0.02:
            continue
        angle = angle_min + idx * angle_increment
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        if abs(angle) <= half_fov_rad and dist < best:
            best = dist
    return best


class FleetSafetyGuardNode(Node):  # type: ignore[misc]
    """ROS 2 rclpy node applying deterministic Fail-Closed velocity filtering."""

    def __init__(self, guard: SafetyGuard | None = None) -> None:
        if not ROS2_AVAILABLE:
            raise RuntimeError(
                "rclpy is not installed in this environment. Run inside the ROS 2 Jazzy Docker container."
            )
        super().__init__("fleet_safety_guard")
        self.guard = guard or SafetyGuard()
        self.estop_active = False
        self._front_lidar: dict[str, float] = {rid: 6.0 for rid in self.guard.robot_specs}
        self._cmd_pubs: dict[str, Any] = {}

        self._event_pub = self.create_publisher(String, "/fleet/safety_events", 10)
        self.create_service(SetBool, "/fleet/emergency_stop", self._handle_estop)

        for rid in self.guard.robot_specs:
            self._cmd_pubs[rid] = self.create_publisher(Twist, f"/{rid}/cmd_vel", 10)
            self.create_subscription(
                LaserScan,
                f"/{rid}/scan",
                lambda msg, r=rid: self._on_scan(r, msg),
                10,
            )
            self.create_subscription(
                Twist,
                f"/{rid}/cmd_vel_raw",
                lambda msg, r=rid: self._on_raw_cmd(r, msg),
                10,
            )

        self.get_logger().info(
            f"FleetSafetyGuardNode active for robots={list(self.guard.robot_specs)}"
        )

    def _handle_estop(self, request: Any, response: Any) -> Any:
        self.estop_active = bool(request.data)
        if self.estop_active:
            for rid, pub in self._cmd_pubs.items():
                pub.publish(Twist())
                self._publish_event(rid, SafetyCode.VIOLATION_ESTOP_ACTIVE, "E-STOP engaged")
        response.success = True
        response.message = f"E-STOP set to {self.estop_active}"
        return response

    def _on_scan(self, robot_id: str, msg: Any) -> None:
        self._front_lidar[robot_id] = extract_front_min_distance(
            list(msg.ranges), msg.angle_min, msg.angle_increment
        )

    def _on_raw_cmd(self, robot_id: str, msg: Any) -> None:
        safe_v, safe_w, code, reason = self.guard.clamp_velocity(
            robot_id=robot_id,
            desired_v=float(msg.linear.x),
            desired_omega=float(msg.angular.z),
            front_lidar_m=self._front_lidar.get(robot_id, 6.0),
            estop_active=self.estop_active,
        )
        out = Twist()
        out.linear.x = safe_v
        out.angular.z = safe_w
        self._cmd_pubs[robot_id].publish(out)
        if code != SafetyCode.OK:
            self._publish_event(robot_id, code, reason)

    def _publish_event(self, robot_id: str, code: SafetyCode, reason: str) -> None:
        evt = self.guard.record_event(robot_id, code, reason)
        msg = String()
        msg.data = json.dumps(evt.model_dump())
        self._event_pub.publish(msg)


def main() -> None:
    if not ROS2_AVAILABLE:
        raise SystemExit("ROS 2 (rclpy) is required. Launch via `docker compose up`.")
    rclpy.init()
    node = FleetSafetyGuardNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
