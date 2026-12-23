"""Pure-Python deterministic Fail-Closed Safety Guard for heterogeneous robot fleets.

This module intentionally has ZERO ROS 2 or LLM dependencies so it can be unit-tested
directly, embedded into the gRPC gateway, and wrapped by the ROS 2 (rclpy) control node.
"""

from __future__ import annotations

import hashlib
import json
import math
from collections.abc import Sequence
from datetime import UTC, datetime
from pathlib import Path

import yaml

from fleet_guard.models import (
    RobotSpec,
    RobotState,
    SafetyCode,
    SafetyEvent,
    SafetyVerdict,
    Waypoint,
)

DEFAULT_WORLD_CONFIG = Path(__file__).resolve().parent.parent / "sim_warehouse" / "world_config.yaml"


def point_in_polygon(x: float, y: float, polygon: Sequence[Sequence[float]]) -> bool:
    """Ray-casting check for whether (x, y) lies inside a 2D polygon."""
    inside = False
    n = len(polygon)
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        intersects = ((yi > y) != (yj > y)) and (
            x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi
        )
        if intersects:
            inside = not inside
        j = i
    return inside


def _point_near_polygon(
    x: float, y: float, polygon: Sequence[Sequence[float]], margin_m: float
) -> bool:
    """Return True if (x, y) is inside polygon or within margin_m of its bounding box/edges."""
    if point_in_polygon(x, y, polygon):
        return True
    if margin_m <= 0.0:
        return False
    # Check 4-directional offset points around robot footprint
    for dx, dy in ((margin_m, 0.0), (-margin_m, 0.0), (0.0, margin_m), (0.0, -margin_m)):
        if point_in_polygon(x + dx, y + dy, polygon):
            return True
    return False


def segment_intersects_polygon(
    p1: tuple[float, float],
    p2: tuple[float, float],
    polygon: Sequence[Sequence[float]],
    margin_m: float = 0.25,
    step_m: float = 0.2,
) -> bool:
    """Sample straight line segment p1->p2 every step_m to detect geofence crossings."""
    dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    steps = max(1, int(math.ceil(dist / step_m)))
    for i in range(steps + 1):
        t = i / steps
        x = p1[0] + t * (p2[0] - p1[0])
        y = p1[1] + t * (p2[1] - p1[1])
        if _point_near_polygon(x, y, polygon, margin_m=margin_m):
            return True
    return False


class SafetyGuard:
    """Deterministic fail-closed safety supervisor enforcing physical fleet invariants."""

    def __init__(self, config_path: Path | str = DEFAULT_WORLD_CONFIG) -> None:
        self.config_path = Path(config_path)
        raw = yaml.safe_load(self.config_path.read_text(encoding="utf-8"))
        self.policy_version: str = raw["policy_version"]
        self.world_width: float = float(raw["world"]["width_m"])
        self.world_height: float = float(raw["world"]["height_m"])
        self.zones: dict[str, dict] = raw["zones"]
        self.restricted_zones: list[dict] = raw.get("restricted_zones", [])
        self.robot_specs: dict[str, RobotSpec] = {
            rid: RobotSpec(robot_id=rid, **spec)
            for rid, spec in raw["robots"].items()
        }
        self._events: list[SafetyEvent] = []

    @property
    def recent_events(self) -> list[SafetyEvent]:
        return list(self._events[-20:])

    def record_event(self, robot_id: str, code: SafetyCode, reason: str) -> SafetyEvent:
        evt = SafetyEvent(
            timestamp=datetime.now(UTC).strftime("%H:%M:%S.%f")[:-3],
            robot_id=robot_id,
            code=code,
            reason=reason,
        )
        self._events.append(evt)
        return evt

    def is_in_restricted_zone(self, x: float, y: float, margin_m: float = 0.0) -> str | None:
        for rz in self.restricted_zones:
            if _point_near_polygon(x, y, rz["polygon"], margin_m=margin_m):
                return rz["name"]
        return None

    def is_charging_destination(self, waypoints: Sequence[Waypoint]) -> bool:
        if not waypoints:
            return False
        last = waypoints[-1]
        x0, y0, x1, y1 = self.zones["Charging"]["bounds"]
        return x0 <= last.x <= x1 and y0 <= last.y <= y1

    def compute_plan_hash(
        self, robot_id: str, waypoints: Sequence[Waypoint], world_version: int
    ) -> str:
        payload = {
            "policy_version": self.policy_version,
            "world_version": world_version,
            "robot_id": robot_id,
            "waypoints": [[round(w.x, 3), round(w.y, 3)] for w in waypoints],
        }
        encoded = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
        return hashlib.sha256(encoded).hexdigest()[:16]

    def validate_plan(
        self,
        robot_state: RobotState,
        waypoints: Sequence[Waypoint],
        requested_speed: float,
        world_version: int,
        estop_active: bool,
    ) -> SafetyVerdict:
        """Dry-run validation of a proposed mission plan; issues plan_hash if safe."""
        spec = self.robot_specs.get(robot_state.robot_id)
        if spec is None:
            return SafetyVerdict(
                allowed=False,
                code=SafetyCode.VIOLATION_UNKNOWN_ROBOT,
                reason=f"Unknown robot_id '{robot_state.robot_id}'.",
            )

        if estop_active:
            reason = "Emergency Stop (E-STOP) is active; all movement plans are blocked."
            self.record_event(spec.robot_id, SafetyCode.VIOLATION_ESTOP_ACTIVE, reason)
            return SafetyVerdict(
                allowed=False, code=SafetyCode.VIOLATION_ESTOP_ACTIVE, reason=reason
            )

        if not waypoints:
            return SafetyVerdict(
                allowed=False,
                code=SafetyCode.VIOLATION_INVALID_PLAN_HASH,
                reason="Waypoint list cannot be empty.",
            )

        # Invariant 1: Low-battery veto (allow only return to Charging zone)
        if (
            robot_state.battery_pct <= spec.low_battery_threshold_pct
            and not self.is_charging_destination(waypoints)
        ):
            reason = (
                f"{spec.robot_id} battery is {robot_state.battery_pct:.1f}% "
                f"(<= {spec.low_battery_threshold_pct:.0f}% threshold). "
                "Only navigation to Charging zone is permitted."
            )
            self.record_event(spec.robot_id, SafetyCode.VIOLATION_LOW_BATTERY, reason)
            return SafetyVerdict(
                allowed=False, code=SafetyCode.VIOLATION_LOW_BATTERY, reason=reason
            )

        # Invariant 2: World bounds & Restricted-Zone geofence segment check
        prev = (robot_state.x, robot_state.y)
        margin = max(0.20, spec.body_radius_m * 0.75)
        for idx, wp in enumerate(waypoints):
            if not (0.35 <= wp.x <= self.world_width - 0.35 and 0.35 <= wp.y <= self.world_height - 0.35):
                reason = f"Waypoint #{idx} ({wp.x:.2f}, {wp.y:.2f}) exceeds safe warehouse bounds."
                self.record_event(spec.robot_id, SafetyCode.VIOLATION_GEOFENCE, reason)
                return SafetyVerdict(
                    allowed=False, code=SafetyCode.VIOLATION_GEOFENCE, reason=reason
                )
            for rz in self.restricted_zones:
                if segment_intersects_polygon(prev, (wp.x, wp.y), rz["polygon"], margin_m=margin):
                    reason = (
                        f"Segment ({prev[0]:.2f},{prev[1]:.2f})->({wp.x:.2f},{wp.y:.2f}) "
                        f"enters forbidden '{rz['name']}'. Route around via Aisle-A or Aisle-B."
                    )
                    self.record_event(spec.robot_id, SafetyCode.VIOLATION_GEOFENCE, reason)
                    return SafetyVerdict(
                        allowed=False, code=SafetyCode.VIOLATION_GEOFENCE, reason=reason
                    )
            prev = (wp.x, wp.y)

        # Invariant 3: Kinematic speed clamping
        safe_speed = min(max(requested_speed if requested_speed > 0 else spec.v_max, 0.15), spec.v_max)
        clamp_note = ""
        if requested_speed > spec.v_max + 1e-6:
            clamp_note = f" (speed clamped {requested_speed:.2f}->{safe_speed:.2f} m/s)"
            self.record_event(
                spec.robot_id,
                SafetyCode.VIOLATION_SPEED_CLAMPED,
                f"Requested speed {requested_speed:.2f} m/s clamped to v_max={safe_speed:.2f} m/s.",
            )

        plan_hash = self.compute_plan_hash(spec.robot_id, waypoints, world_version)
        return SafetyVerdict(
            allowed=True,
            code=SafetyCode.OK,
            reason=f"Plan approved for {spec.robot_id}{clamp_note}.",
            plan_hash=plan_hash,
            clamped_speed=safe_speed,
        )

    def authorize_dispatch(
        self,
        robot_state: RobotState,
        waypoints: Sequence[Waypoint],
        plan_hash: str,
        requested_speed: float,
        world_version: int,
        estop_active: bool,
    ) -> SafetyVerdict:
        """Two-phase commit gate: re-runs all checks AND requires matching plan_hash."""
        verdict = self.validate_plan(
            robot_state=robot_state,
            waypoints=waypoints,
            requested_speed=requested_speed,
            world_version=world_version,
            estop_active=estop_active,
        )
        if not verdict.allowed:
            return verdict
        if not plan_hash or plan_hash != verdict.plan_hash:
            reason = (
                "Missing or stale plan_hash. Call validate_mission_plan before dispatch_robot "
                f"(expected {verdict.plan_hash}, got '{plan_hash}')."
            )
            self.record_event(
                robot_state.robot_id, SafetyCode.VIOLATION_INVALID_PLAN_HASH, reason
            )
            return SafetyVerdict(
                allowed=False,
                code=SafetyCode.VIOLATION_INVALID_PLAN_HASH,
                reason=reason,
            )
        return verdict

    def clamp_velocity(
        self,
        robot_id: str,
        desired_v: float,
        desired_omega: float,
        front_lidar_m: float,
        estop_active: bool,
    ) -> tuple[float, float, SafetyCode, str]:
        """20 Hz real-time velocity filter enforcing E-STOP, LiDAR collision stop, and kinematics."""
        spec = self.robot_specs.get(robot_id)
        if spec is None:
            return 0.0, 0.0, SafetyCode.VIOLATION_UNKNOWN_ROBOT, f"Unknown robot {robot_id}"

        if estop_active:
            return 0.0, 0.0, SafetyCode.VIOLATION_ESTOP_ACTIVE, "E-STOP active"

        if desired_v > 0.0 and front_lidar_m < spec.min_lidar_safe_m:
            reason = (
                f"LiDAR obstacle at {front_lidar_m:.2f}m < safe limit "
                f"{spec.min_lidar_safe_m:.2f}m; forcing zero linear velocity."
            )
            return 0.0, 0.0, SafetyCode.VIOLATION_COLLISION_RISK, reason

        safe_v = max(-spec.v_max * 0.5, min(spec.v_max, desired_v))
        safe_omega = max(-spec.omega_max, min(spec.omega_max, desired_omega))
        return safe_v, safe_omega, SafetyCode.OK, "OK"
