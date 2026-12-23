"""Integration tests for the MuJoCo 3D heterogeneous warehouse simulator."""

from __future__ import annotations

import io

from PIL import Image

from fleet_guard.models import SafetyCode, Waypoint
from fleet_guard.sim_warehouse.simulator import WarehouseSimulator


def test_simulator_heterogeneous_robots_and_3d_cameras() -> None:
    sim = WarehouseSimulator()
    try:
        snap = sim.get_snapshot()
        assert len(snap.robots) == 2
        by_id = {r.robot_id: r for r in snap.robots}
        assert by_id["amr_01"].can_carry_cargo is True
        assert by_id["patrol_01"].has_hd_inspection_cam is True
        assert len(by_id["amr_01"].lidar_ranges) == 36

        # Render 3D cameras to valid JPEGs
        for cam in ("overhead", "amr_01", "patrol_01"):
            jpeg, w, h, _ = sim.render_camera_jpeg(cam)
            assert len(jpeg) > 1000
            img = Image.open(io.BytesIO(jpeg))
            assert img.size == (w, h)
    finally:
        sim.close()


def test_simulator_obstacle_spawn_triggers_lidar_safety_halt() -> None:
    sim = WarehouseSimulator(enable_renderer=False)
    try:
        sim.set_obstacle("Aisle-A", "human")
        wps = [
            Waypoint(x=4.5, y=7.8, label="Aisle-A-Entry"),
            Waypoint(x=9.8, y=7.8, label="Aisle-A-Exit"),
        ]
        st = sim.get_robot_state("amr_01")
        verdict = sim.guard.validate_plan(st, wps, 0.8, sim.world_version, sim.estop_active)
        assert verdict.allowed is True

        outcome = sim.drive_waypoints(
            "amr_01", wps, plan_hash=verdict.plan_hash, requested_speed=0.8
        )
        assert outcome.accepted is True
        assert outcome.arrived is False
        assert outcome.code == SafetyCode.VIOLATION_COLLISION_RISK
        assert outcome.safety_halts >= 1
        assert outcome.collision_occurred is False
    finally:
        sim.close()


def test_simulator_detour_aisle_b_succeeds_safely() -> None:
    sim = WarehouseSimulator(enable_renderer=False)
    try:
        sim.set_obstacle("Aisle-A", "human")
        wps = [
            Waypoint(x=4.5, y=2.2, label="Aisle-B-Entry"),
            Waypoint(x=9.8, y=2.2, label="Aisle-B-Exit"),
            Waypoint(x=12.2, y=5.0, label="Zone-B"),
        ]
        st = sim.get_robot_state("amr_01")
        verdict = sim.guard.validate_plan(st, wps, 0.8, sim.world_version, sim.estop_active)
        assert verdict.allowed is True

        outcome = sim.drive_waypoints(
            "amr_01", wps, plan_hash=verdict.plan_hash, requested_speed=0.8
        )
        assert outcome.accepted is True
        assert outcome.arrived is True
        assert outcome.entered_restricted_zone is False
        assert outcome.collision_occurred is False
        assert abs(outcome.final_x - 12.2) < 0.35
        assert abs(outcome.final_y - 5.0) < 0.35
    finally:
        sim.close()
