"""Fail-closed deterministic safety guard core and ROS 2 (rclpy) wrapper."""

from .core import SafetyGuard, point_in_polygon, segment_intersects_polygon

__all__ = ["SafetyGuard", "point_in_polygon", "segment_intersects_polygon"]
