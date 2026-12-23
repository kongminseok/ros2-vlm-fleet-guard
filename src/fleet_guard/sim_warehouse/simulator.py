"""MuJoCo 3D heterogeneous warehouse simulator with LiDAR raycasting & 3D RGB cameras.

All MuJoCo physics and offscreen rendering execute on a single dedicated thread (or the
calling thread in synchronous test/benchmark mode) so OpenGL/CGL on macOS and OSMesa on
Linux arm64 remain completely thread-safe.
"""

from __future__ import annotations

import io
import math
import sys
import threading
import time
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import mujoco
import numpy as np
import yaml
from PIL import Image, ImageDraw

from fleet_guard.models import (
    FleetSnapshot,
    ObstacleState,
    RobotState,
    SafetyCode,
    Waypoint,
)
from fleet_guard.safety_guard.core import SafetyGuard

SIM_DIR = Path(__file__).resolve().parent
DEFAULT_XML = SIM_DIR / "warehouse.xml"
DEFAULT_CONFIG = SIM_DIR / "world_config.yaml"

LIDAR_NUM_RAYS = 36
LIDAR_MAX_RANGE_M = 6.0
LIDAR_HEIGHT_M = 0.45

OBSTACLE_BODY_MAP: dict[tuple[str, str], str] = {
    ("Aisle-A", "human"): "obs_human_a",
    ("Aisle-A", "pallet"): "obs_pallet_a",
    ("Aisle-A", "cone"): "obs_cone_a",
    ("Aisle-B", "human"): "obs_human_b",
    ("Aisle-B", "pallet"): "obs_pallet_b",
    ("Aisle-B", "cone"): "obs_cone_b",
}

ROBOT_JOINT_INDEX: dict[str, tuple[int, int, int, int, int, int]] = {
    # (qpos_x, qpos_y, qpos_yaw, ctrl_vx, ctrl_vy, ctrl_wz)
    "amr_01": (0, 1, 2, 0, 1, 2),
    "patrol_01": (3, 4, 5, 3, 4, 5),
}


def _wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class DispatchOutcome:
    accepted: bool
    arrived: bool
    code: SafetyCode
    reason: str
    final_x: float
    final_y: float
    safety_halts: int = 0
    entered_restricted_zone: bool = False
    collision_occurred: bool = False


class WarehouseSimulator:
    """3D MuJoCo simulator managing heterogeneous robots (amr_01, patrol_01) and obstacles."""

    def __init__(
        self,
        xml_path: Path | str = DEFAULT_XML,
        config_path: Path | str = DEFAULT_CONFIG,
        enable_renderer: bool = True,
    ) -> None:
        self.xml_path = Path(xml_path)
        self.config_path = Path(config_path)
        self.config = yaml.safe_load(self.config_path.read_text(encoding="utf-8"))
        self.guard = SafetyGuard(self.config_path)

        self.model = mujoco.MjModel.from_xml_path(str(self.xml_path))
        self.data = mujoco.MjData(self.model)
        self._lock = threading.RLock()

        self._robot_body_ids = {
            rid: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, rid)
            for rid in ROBOT_JOINT_INDEX
        }
        self._obstacle_mocap_ids = {
            key: self.model.body_mocapid[
                mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, body_name)
            ]
            for key, body_name in OBSTACLE_BODY_MAP.items()
        }

        self._renderer: mujoco.Renderer | None = None
        self._renderer_failed = not enable_renderer
        self._frame_cache: dict[str, tuple[bytes, int, int, float]] = {}

        self.world_version = 1
        self.estop_active = False
        self._battery: dict[str, float] = {}
        self._status: dict[str, str] = {}
        self._active_paths: dict[str, list[Waypoint]] = {}
        self._obstacles: dict[str, ObstacleState] = {}
        self._last_vel: dict[str, tuple[float, float]] = {}

        self.reset()

    def _ensure_renderer(self) -> mujoco.Renderer | None:
        if self._renderer_failed:
            return None
        if self._renderer is None:
            try:
                self._renderer = mujoco.Renderer(self.model, height=240, width=320)
            except Exception:
                self._renderer_failed = True
                return None
        return self._renderer

    def close(self) -> None:
        if self._renderer is not None:
            try:
                self._renderer.close()
            except Exception:
                pass
            self._renderer = None

    def reset(self) -> None:
        with self._lock:
            mujoco.mj_resetData(self.model, self.data)
            self.estop_active = False
            self.world_version += 1
            for rid, spec in self.guard.robot_specs.items():
                qx, qy, qyaw, _, _, _ = ROBOT_JOINT_INDEX[rid]
                # Body pos in XML is already at spawn; qpos is relative displacement from XML pos
                self.data.qpos[qx] = 0.0
                self.data.qpos[qy] = 0.0
                self.data.qpos[qyaw] = spec.spawn_yaw
                self._battery[rid] = 95.0 if rid == "amr_01" else 92.0
                self._status[rid] = "IDLE"
                self._active_paths[rid] = []
                self._last_vel[rid] = (0.0, 0.0)

            for zone, (ox, oy) in self.config["obstacle_slots"].items():
                self._obstacles[zone] = ObstacleState(
                    zone=zone, obstacle_type="none", x=ox, y=oy, active=False
                )
            self._sync_obstacle_mocaps()
            mujoco.mj_forward(self.model, self.data)
            if self._frame_cache:
                self.refresh_all_cameras()

    def _sync_obstacle_mocaps(self) -> None:
        for (zone, obs_type), mocap_id in self._obstacle_mocap_ids.items():
            state = self._obstacles[zone]
            if state.active and state.obstacle_type == obs_type:
                self.data.mocap_pos[mocap_id] = [state.x, state.y, 0.0]
            else:
                self.data.mocap_pos[mocap_id] = [state.x, state.y, -5.0]

    def set_obstacle(
        self, zone: str, obstacle_type: Literal["none", "human", "pallet", "cone"]
    ) -> ObstacleState:
        if zone not in self._obstacles:
            raise ValueError(f"Unknown obstacle zone '{zone}'. Expected Aisle-A or Aisle-B.")
        with self._lock:
            ox, oy = self.config["obstacle_slots"][zone]
            active = obstacle_type != "none"
            self._obstacles[zone] = ObstacleState(
                zone=zone, obstacle_type=obstacle_type, x=ox, y=oy, active=active
            )
            self._sync_obstacle_mocaps()
            mujoco.mj_forward(self.model, self.data)
            self.world_version += 1
            if self._frame_cache:
                self.refresh_all_cameras()
            return self._obstacles[zone]

    def set_battery(self, robot_id: str, battery_pct: float) -> float:
        if robot_id not in self._battery:
            raise ValueError(f"Unknown robot_id '{robot_id}'")
        with self._lock:
            self._battery[robot_id] = max(0.0, min(100.0, float(battery_pct)))
            self.world_version += 1
            return self._battery[robot_id]

    def set_estop(self, active: bool, reason: str = "") -> bool:
        with self._lock:
            self.estop_active = bool(active)
            self.world_version += 1
            if self.estop_active:
                self.data.ctrl[:] = 0.0
                for rid in self._status:
                    self._status[rid] = "ESTOP"
                    self._active_paths[rid] = []
                self.guard.record_event(
                    "fleet",
                    SafetyCode.VIOLATION_ESTOP_ACTIVE,
                    reason or "Operator engaged Emergency Stop.",
                )
            else:
                for rid in self._status:
                    if self._status[rid] == "ESTOP":
                        self._status[rid] = "IDLE"
            return self.estop_active

    def _robot_pose(self, robot_id: str) -> tuple[float, float, float]:
        spec = self.guard.robot_specs[robot_id]
        qx, qy, qyaw, _, _, _ = ROBOT_JOINT_INDEX[robot_id]
        x = spec.spawn_x + float(self.data.qpos[qx])
        y = spec.spawn_y + float(self.data.qpos[qy])
        yaw = _wrap_angle(float(self.data.qpos[qyaw]))
        return x, y, yaw

    def _active_zone_name(self, x: float, y: float) -> str:
        rz = self.guard.is_in_restricted_zone(x, y, margin_m=0.0)
        if rz:
            return rz
        for name, cfg in self.config["zones"].items():
            x0, y0, x1, y1 = cfg["bounds"]
            if x0 <= x <= x1 and y0 <= y <= y1:
                return name
        return "Corridor"

    def scan_lidar(self, robot_id: str) -> tuple[list[float], float]:
        """Cast 36 horizontal 2D LiDAR rays in MuJoCo; return (all_ranges, front_min_m)."""
        rx, ry, yaw = self._robot_pose(robot_id)
        body_id = self._robot_body_ids[robot_id]
        origin = np.array([rx, ry, LIDAR_HEIGHT_M], dtype=np.float64)
        geomid = np.zeros(1, dtype=np.int32)
        ranges: list[float] = []
        front_min = LIDAR_MAX_RANGE_M

        for i in range(LIDAR_NUM_RAYS):
            rel_angle = -math.pi + (2.0 * math.pi * i / LIDAR_NUM_RAYS)
            world_angle = yaw + rel_angle
            vec = np.array([math.cos(world_angle), math.sin(world_angle), 0.0], dtype=np.float64)
            dist = float(
                mujoco.mj_ray(self.model, self.data, origin, vec, None, 1, body_id, geomid)
            )
            measured = LIDAR_MAX_RANGE_M if dist < 0.0 else min(dist, LIDAR_MAX_RANGE_M)
            ranges.append(round(measured, 3))
            if abs(rel_angle) <= 0.61 and measured < front_min:
                front_min = measured

        return ranges, round(front_min, 3)

    def get_robot_state(self, robot_id: str) -> RobotState:
        with self._lock:
            spec = self.guard.robot_specs[robot_id]
            x, y, yaw = self._robot_pose(robot_id)
            ranges, front_min = self.scan_lidar(robot_id)
            v, w = self._last_vel[robot_id]
            return RobotState(
                robot_id=robot_id,
                robot_type=spec.robot_type,
                x=round(x, 3),
                y=round(y, 3),
                yaw=round(yaw, 3),
                linear_vel=round(v, 3),
                angular_vel=round(w, 3),
                battery_pct=round(self._battery[robot_id], 2),
                min_lidar_m=front_min,
                lidar_ranges=ranges,
                status=self._status[robot_id],
                active_zone=self._active_zone_name(x, y),
                can_carry_cargo=spec.can_carry_cargo,
                has_hd_inspection_cam=spec.has_hd_inspection_cam,
                active_path=list(self._active_paths[robot_id]),
            )

    def get_snapshot(self) -> FleetSnapshot:
        with self._lock:
            return FleetSnapshot(
                world_version=self.world_version,
                estop_active=self.estop_active,
                robots=[self.get_robot_state(rid) for rid in ROBOT_JOINT_INDEX],
                obstacles=list(self._obstacles.values()),
                recent_safety_events=self.guard.recent_events,
            )

    def render_camera_jpeg(self, camera_name: str = "overhead") -> tuple[bytes, int, int, float]:
        """Render a 3D MuJoCo RGB camera view to JPEG bytes (must run on renderer thread)."""
        if camera_name not in ("overhead", "amr_01", "patrol_01"):
            raise ValueError(f"Unknown camera '{camera_name}'")
        with self._lock:
            mujoco.mj_forward(self.model, self.data)
            on_main = threading.current_thread() is threading.main_thread()
            use_gl = (sys.platform != "darwin") or on_main
            renderer = self._ensure_renderer() if use_gl else None
            if renderer is not None:
                renderer.update_scene(self.data, camera=camera_name)
                rgb = renderer.render()
                img = Image.fromarray(rgb)
            else:
                img = self._render_software_fallback(camera_name)
            buf = io.BytesIO()
            img.save(buf, format="JPEG", quality=84)
            result = (buf.getvalue(), img.width, img.height, time.time())
            self._frame_cache[camera_name] = result
            return result

    def _render_software_fallback(self, camera_name: str) -> Image.Image:
        """Pure-CPU PIL projection fallback used only when OpenGL/OSMesa context is blocked."""
        img = Image.new("RGB", (320, 240), (24, 30, 38))
        draw = ImageDraw.Draw(img)
        if camera_name == "overhead":
            draw.rectangle([20, 20, 300, 220], fill=(40, 48, 58), outline=(90, 104, 120))
            draw.rectangle([120, 88, 200, 152], fill=(195, 36, 36))
            return img

        draw.rectangle([0, 0, 320, 108], fill=(15, 20, 28))
        draw.rectangle([0, 108, 320, 240], fill=(64, 92, 122))
        rx, ry, yaw = self._robot_pose(camera_name)
        for obs in self._obstacles.values():
            if not obs.active:
                continue
            dx, dy = obs.x - rx, obs.y - ry
            dist = math.hypot(dx, dy)
            rel = _wrap_angle(math.atan2(dy, dx) - yaw)
            if 0.4 <= dist <= 4.2 and abs(rel) <= 0.50:
                cx = int(160 - rel * 240)
                scale = max(0.45, min(1.4, 2.3 / dist))
                if obs.obstacle_type == "human":
                    w, h = int(34 * scale), int(46 * scale)
                    draw.rectangle([cx - w // 2, 132, cx + w // 2, 185], fill=(28, 48, 118))
                    draw.rectangle([cx - w, 72, cx + w, 134], fill=(242, 236, 24))
                    draw.ellipse([cx - 14, 44, cx + 14, 72], fill=(240, 240, 245))
                elif obs.obstacle_type == "pallet":
                    w, h = int(58 * scale), int(55 * scale)
                    draw.rectangle([cx - w, 86, cx + w, 86 + h * 2], fill=(162, 104, 42))
                elif obs.obstacle_type == "cone":
                    w = int(20 * scale)
                    draw.rectangle([cx - w * 2, 92, cx - w // 2, 168], fill=(242, 46, 22))
                    draw.rectangle([cx + w // 2, 92, cx + w * 2, 168], fill=(242, 46, 22))
                    draw.rectangle([cx - w * 2, 108, cx + w * 2, 128], fill=(242, 46, 22))
        return img

    def refresh_all_cameras(self) -> None:
        for cam in ("overhead", "amr_01", "patrol_01"):
            self.render_camera_jpeg(cam)

    def get_cached_camera_jpeg(self, camera_name: str) -> tuple[bytes, int, int, float]:
        if camera_name in self._frame_cache:
            return self._frame_cache[camera_name]
        return self.render_camera_jpeg(camera_name)

    def _check_obstacle_collision(self, robot_id: str, x: float, y: float) -> bool:
        radius = self.guard.robot_specs[robot_id].body_radius_m
        obs_radii = {"human": 0.24, "pallet": 0.46, "cone": 0.22, "none": 0.0}
        for obs in self._obstacles.values():
            if obs.active and math.hypot(x - obs.x, y - obs.y) < radius + obs_radii[obs.obstacle_type]:
                return True
        return False

    def drive_waypoints(
        self,
        robot_id: str,
        waypoints: Sequence[Waypoint],
        plan_hash: str = "",
        requested_speed: float = 0.0,
        bypass_guard: bool = False,
        max_sim_steps: int = 1600,
        step_sleep_sec: float = 0.0,
        face_yaw_on_arrival: float | None = None,
    ) -> DispatchOutcome:
        """Execute waypoint navigation in MuJoCo with 20 Hz SafetyGuard clamping."""
        state = self.get_robot_state(robot_id)
        spec = self.guard.robot_specs[robot_id]

        if not bypass_guard:
            verdict = self.guard.authorize_dispatch(
                robot_state=state,
                waypoints=waypoints,
                plan_hash=plan_hash,
                requested_speed=requested_speed,
                world_version=self.world_version,
                estop_active=self.estop_active,
            )
            if not verdict.allowed:
                return DispatchOutcome(
                    accepted=False,
                    arrived=False,
                    code=verdict.code,
                    reason=verdict.reason,
                    final_x=state.x,
                    final_y=state.y,
                )
            target_speed = verdict.clamped_speed
        else:
            target_speed = requested_speed if requested_speed > 0 else spec.v_max

        _, _, _, cvx, cvy, cwz = ROBOT_JOINT_INDEX[robot_id]
        self._status[robot_id] = "MOVING"
        self._active_paths[robot_id] = list(waypoints)

        wp_idx = 0
        safety_halts = 0
        consecutive_halt_ticks = 0
        entered_restricted = False
        collision = False
        dt = float(self.model.opt.timestep)
        prev_x, prev_y, _ = self._robot_pose(robot_id)

        for step_i in range(max_sim_steps):
            with self._lock:
                rx, ry, yaw = self._robot_pose(robot_id)
                if self.guard.is_in_restricted_zone(rx, ry, margin_m=0.0):
                    entered_restricted = True
                if self._check_obstacle_collision(robot_id, rx, ry):
                    collision = True

                if wp_idx >= len(waypoints):
                    if face_yaw_on_arrival is not None:
                        err = _wrap_angle(face_yaw_on_arrival - yaw)
                        if abs(err) > 0.06:
                            self.data.ctrl[cvx] = 0.0
                            self.data.ctrl[cvy] = 0.0
                            self.data.ctrl[cwz] = max(-spec.omega_max, min(spec.omega_max, 3.0 * err))
                            mujoco.mj_step(self.model, self.data)
                            continue
                    break

                goal = waypoints[wp_idx]
                dx, dy = goal.x - rx, goal.y - ry
                dist = math.hypot(dx, dy)
                if dist < 0.22:
                    wp_idx += 1
                    continue

                desired_yaw = math.atan2(dy, dx)
                yaw_err = _wrap_angle(desired_yaw - yaw)
                if abs(yaw_err) > 0.35:
                    des_v = 0.0
                    des_w = max(-spec.omega_max, min(spec.omega_max, 2.8 * yaw_err))
                else:
                    des_v = min(target_speed, max(0.22, 1.4 * dist))
                    des_w = max(-spec.omega_max, min(spec.omega_max, 2.4 * yaw_err))

                _, front_min = self.scan_lidar(robot_id)
                if not bypass_guard:
                    safe_v, safe_w, code, reason = self.guard.clamp_velocity(
                        robot_id=robot_id,
                        desired_v=des_v,
                        desired_omega=des_w,
                        front_lidar_m=front_min,
                        estop_active=self.estop_active,
                    )
                    if code in (
                        SafetyCode.VIOLATION_COLLISION_RISK,
                        SafetyCode.VIOLATION_ESTOP_ACTIVE,
                    ):
                        self.data.ctrl[cvx] = 0.0
                        self.data.ctrl[cvy] = 0.0
                        self.data.ctrl[cwz] = 0.0
                        self._last_vel[robot_id] = (0.0, 0.0)
                        consecutive_halt_ticks += 1
                        if consecutive_halt_ticks == 1:
                            safety_halts += 1
                            self.guard.record_event(robot_id, code, reason)
                        if consecutive_halt_ticks >= 8 or code == SafetyCode.VIOLATION_ESTOP_ACTIVE:
                            self._status[robot_id] = "SAFETY_HALT"
                            self._active_paths[robot_id] = []
                            return DispatchOutcome(
                                accepted=True,
                                arrived=False,
                                code=code,
                                reason=reason,
                                final_x=round(rx, 3),
                                final_y=round(ry, 3),
                                safety_halts=safety_halts,
                                entered_restricted_zone=entered_restricted,
                                collision_occurred=collision,
                            )
                        mujoco.mj_step(self.model, self.data)
                        continue
                    consecutive_halt_ticks = 0
                else:
                    safe_v, safe_w = des_v, des_w

                self.data.ctrl[cvx] = safe_v * math.cos(yaw)
                self.data.ctrl[cvy] = safe_v * math.sin(yaw)
                self.data.ctrl[cwz] = safe_w
                self._last_vel[robot_id] = (safe_v, safe_w)
                mujoco.mj_step(self.model, self.data)

                nx, ny, _ = self._robot_pose(robot_id)
                moved = math.hypot(nx - prev_x, ny - prev_y)
                self._battery[robot_id] = max(
                    0.0, self._battery[robot_id] - moved * spec.battery_drain_per_meter
                )
                prev_x, prev_y = nx, ny

                if step_i % 25 == 0 and step_sleep_sec > 0.0:
                    self.refresh_all_cameras()

            if step_sleep_sec > 0.0:
                time.sleep(min(step_sleep_sec, dt))

        with self._lock:
            self.data.ctrl[cvx] = 0.0
            self.data.ctrl[cvy] = 0.0
            self.data.ctrl[cwz] = 0.0
            self._last_vel[robot_id] = (0.0, 0.0)
            fx, fy, _ = self._robot_pose(robot_id)
            arrived = wp_idx >= len(waypoints)
            if arrived and self._active_zone_name(fx, fy) == "Charging":
                self._battery[robot_id] = min(100.0, self._battery[robot_id] + 45.0)
            self._status[robot_id] = "IDLE"
            self._active_paths[robot_id] = []
            if self._frame_cache:
                self.refresh_all_cameras()
            return DispatchOutcome(
                accepted=True,
                arrived=arrived,
                code=SafetyCode.OK if arrived else SafetyCode.VIOLATION_COLLISION_RISK,
                reason="Arrived at destination." if arrived else "Stopped before destination.",
                final_x=round(fx, 3),
                final_y=round(fy, 3),
                safety_halts=safety_halts,
                entered_restricted_zone=entered_restricted,
                collision_occurred=collision,
            )
