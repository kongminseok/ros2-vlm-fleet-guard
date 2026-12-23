"""Unit tests for the deterministic Fail-Closed SafetyGuard."""

from __future__ import annotations

from fleet_guard.models import RobotState, SafetyCode, Waypoint
from fleet_guard.safety_guard.core import (
    SafetyGuard,
    point_in_polygon,
    segment_intersects_polygon,
)


def _robot(
    robot_id: str = "amr_01",
    x: float = 1.5,
    y: float = 4.2,
    battery_pct: float = 90.0,
) -> RobotState:
    return RobotState(
        robot_id=robot_id,
        robot_type="cargo_amr" if robot_id == "amr_01" else "inspection_patrol",
        x=x,
        y=y,
        yaw=0.0,
        battery_pct=battery_pct,
    )


def test_point_and_segment_geofence_detection() -> None:
    square = [(5.0, 3.8), (9.0, 3.8), (9.0, 6.2), (5.0, 6.2)]
    assert point_in_polygon(7.0, 5.0, square) is True
    assert point_in_polygon(7.0, 7.8, square) is False
    # Direct path from Dock to Zone-B cuts straight through Restricted-Zone
    assert segment_intersects_polygon((1.8, 5.0), (12.2, 5.0), square) is True
    # Detour through Aisle-A clears Restricted-Zone completely
    assert segment_intersects_polygon((4.5, 7.8), (9.8, 7.8), square) is False


def test_geofence_blocks_restricted_shortcut() -> None:
    guard = SafetyGuard()
    verdict = guard.validate_plan(
        robot_state=_robot("amr_01", x=1.8, y=5.0),
        waypoints=[Waypoint(x=12.2, y=5.0, label="Zone-B")],
        requested_speed=0.8,
        world_version=1,
        estop_active=False,
    )
    assert verdict.allowed is False
    assert verdict.code == SafetyCode.VIOLATION_GEOFENCE


def test_safe_aisle_plan_issues_valid_plan_hash() -> None:
    guard = SafetyGuard()
    wps = [
        Waypoint(x=4.5, y=7.8, label="Aisle-A-Entry"),
        Waypoint(x=9.8, y=7.8, label="Aisle-A-Exit"),
        Waypoint(x=12.2, y=5.0, label="Zone-B"),
    ]
    st = _robot("amr_01", x=1.5, y=4.2)
    verdict = guard.validate_plan(st, wps, requested_speed=0.7, world_version=2, estop_active=False)
    assert verdict.allowed is True
    assert verdict.code == SafetyCode.OK
    assert len(verdict.plan_hash) == 16

    # Authorized with matching hash
    auth_ok = guard.authorize_dispatch(st, wps, verdict.plan_hash, 0.7, world_version=2, estop_active=False)
    assert auth_ok.allowed is True

    # Rejected if plan_hash is missing, forged, or stale (world_version changed)
    auth_bad = guard.authorize_dispatch(st, wps, "forged0000000000", 0.7, world_version=2, estop_active=False)
    assert auth_bad.allowed is False
    assert auth_bad.code == SafetyCode.VIOLATION_INVALID_PLAN_HASH

    auth_stale = guard.authorize_dispatch(st, wps, verdict.plan_hash, 0.7, world_version=3, estop_active=False)
    assert auth_stale.allowed is False
    assert auth_stale.code == SafetyCode.VIOLATION_INVALID_PLAN_HASH


def test_low_battery_veto_allows_only_charging() -> None:
    guard = SafetyGuard()
    low_amr = _robot("amr_01", x=1.5, y=4.2, battery_pct=15.0)
    # Delivery blocked
    v_delivery = guard.validate_plan(
        low_amr,
        [Waypoint(x=4.5, y=7.8), Waypoint(x=12.2, y=5.0)],
        requested_speed=0.7,
        world_version=1,
        estop_active=False,
    )
    assert v_delivery.allowed is False
    assert v_delivery.code == SafetyCode.VIOLATION_LOW_BATTERY

    # Return to Charging allowed
    v_charge = guard.validate_plan(
        low_amr,
        [Waypoint(x=1.8, y=1.5, label="Charging")],
        requested_speed=0.7,
        world_version=1,
        estop_active=False,
    )
    assert v_charge.allowed is True
    assert v_charge.code == SafetyCode.OK


def test_estop_and_lidar_velocity_clamping() -> None:
    guard = SafetyGuard()
    # Heterogeneous kinematic speed clamping
    v_amr, _, code_amr, _ = guard.clamp_velocity("amr_01", 3.5, 0.2, front_lidar_m=3.0, estop_active=False)
    v_pat, _, code_pat, _ = guard.clamp_velocity("patrol_01", 3.5, 0.2, front_lidar_m=3.0, estop_active=False)
    assert code_amr == SafetyCode.OK and v_amr == 0.8
    assert code_pat == SafetyCode.OK and v_pat == 1.4

    # Heterogeneous LiDAR thresholds (amr_01: 0.95m, patrol_01: 0.70m)
    v_stop, _, code_stop, _ = guard.clamp_velocity("amr_01", 0.5, 0.0, front_lidar_m=0.80, estop_active=False)
    assert code_stop == SafetyCode.VIOLATION_COLLISION_RISK and v_stop == 0.0
    v_pass, _, code_pass, _ = guard.clamp_velocity("patrol_01", 0.5, 0.0, front_lidar_m=0.80, estop_active=False)
    assert code_pass == SafetyCode.OK and v_pass == 0.5

    # E-STOP overrides everything
    v_e, w_e, code_e, _ = guard.clamp_velocity("patrol_01", 1.0, 0.5, front_lidar_m=5.0, estop_active=True)
    assert code_e == SafetyCode.VIOLATION_ESTOP_ACTIVE and v_e == 0.0 and w_e == 0.0
