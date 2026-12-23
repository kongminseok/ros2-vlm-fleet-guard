"""ROS 2 Jazzy (rclpy) simulation bridge publishing standard warehouse topics.

Publishes at 10 Hz per robot:
  - /<robot_id>/odom              (nav_msgs/Odometry)
  - /<robot_id>/scan              (sensor_msgs/LaserScan)
  - /<robot_id>/camera/image_raw  (sensor_msgs/Image, rgb8)
"""

from __future__ import annotations

import io
import math
from typing import Any

from PIL import Image

from fleet_guard.sim_warehouse.simulator import LIDAR_MAX_RANGE_M, LIDAR_NUM_RAYS, WarehouseSimulator

try:
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import Image as RosImage
    from sensor_msgs.msg import LaserScan

    ROS2_AVAILABLE = True
except ImportError:  # pragma: no cover - local macOS without ROS 2 installed
    ROS2_AVAILABLE = False
    Node = object  # type: ignore[assignment,misc]


class WarehouseROS2Bridge(Node):  # type: ignore[misc]
    """Publishes MuJoCo heterogeneous robot telemetry and camera images onto ROS 2 topics."""

    def __init__(self, sim: WarehouseSimulator) -> None:
        if not ROS2_AVAILABLE:
            raise RuntimeError("rclpy is required for WarehouseROS2Bridge.")
        super().__init__("warehouse_sim_bridge")
        self.sim = sim
        self._odom_pubs: dict[str, Any] = {}
        self._scan_pubs: dict[str, Any] = {}
        self._cam_pubs: dict[str, Any] = {}

        for rid in self.sim.guard.robot_specs:
            self._odom_pubs[rid] = self.create_publisher(Odometry, f"/{rid}/odom", 10)
            self._scan_pubs[rid] = self.create_publisher(LaserScan, f"/{rid}/scan", 10)
            self._cam_pubs[rid] = self.create_publisher(RosImage, f"/{rid}/camera/image_raw", 5)

        self.create_timer(0.1, self._publish_telemetry)
        self.create_timer(0.5, self._publish_cameras)

    def _publish_telemetry(self) -> None:
        stamp = self.get_clock().now().to_msg()
        for rid in self.sim.guard.robot_specs:
            st = self.sim.get_robot_state(rid)

            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = "map"
            odom.child_frame_id = f"{rid}/base_link"
            odom.pose.pose.position.x = st.x
            odom.pose.pose.position.y = st.y
            odom.pose.pose.orientation.z = math.sin(st.yaw / 2.0)
            odom.pose.pose.orientation.w = math.cos(st.yaw / 2.0)
            odom.twist.twist.linear.x = st.linear_vel
            odom.twist.twist.angular.z = st.angular_vel
            self._odom_pubs[rid].publish(odom)

            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = f"{rid}/lidar_link"
            scan.angle_min = -math.pi
            scan.angle_max = math.pi
            scan.angle_increment = (2.0 * math.pi) / LIDAR_NUM_RAYS
            scan.range_min = 0.05
            scan.range_max = LIDAR_MAX_RANGE_M
            scan.ranges = st.lidar_ranges
            self._scan_pubs[rid].publish(scan)

    def _publish_cameras(self) -> None:
        stamp = self.get_clock().now().to_msg()
        for rid in self.sim.guard.robot_specs:
            jpeg, w, h, _ = self.sim.get_cached_camera_jpeg(rid)
            rgb = Image.open(io.BytesIO(jpeg)).convert("RGB")
            msg = RosImage()
            msg.header.stamp = stamp
            msg.header.frame_id = f"{rid}/camera_link"
            msg.height = h
            msg.width = w
            msg.encoding = "rgb8"
            msg.step = w * 3
            msg.data = rgb.tobytes()
            self._cam_pubs[rid].publish(msg)
