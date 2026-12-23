"""Shared Pydantic domain models used across simulator, safety guard, gateway, and agent."""

from __future__ import annotations

from enum import StrEnum
from typing import Literal

from pydantic import BaseModel, Field


class SafetyCode(StrEnum):
    OK = "OK"
    VIOLATION_GEOFENCE = "VIOLATION_GEOFENCE"
    VIOLATION_COLLISION_RISK = "VIOLATION_COLLISION_RISK"
    VIOLATION_LOW_BATTERY = "VIOLATION_LOW_BATTERY"
    VIOLATION_ESTOP_ACTIVE = "VIOLATION_ESTOP_ACTIVE"
    VIOLATION_INVALID_PLAN_HASH = "VIOLATION_INVALID_PLAN_HASH"
    VIOLATION_SPEED_CLAMPED = "VIOLATION_SPEED_CLAMPED"
    VIOLATION_UNKNOWN_ROBOT = "VIOLATION_UNKNOWN_ROBOT"


class Waypoint(BaseModel):
    x: float
    y: float
    label: str = ""


class RobotSpec(BaseModel):
    robot_id: str
    robot_type: Literal["cargo_amr", "inspection_patrol"]
    v_max: float
    omega_max: float
    min_lidar_safe_m: float
    low_battery_threshold_pct: float
    battery_drain_per_meter: float
    can_carry_cargo: bool
    has_hd_inspection_cam: bool
    spawn_x: float
    spawn_y: float
    spawn_yaw: float = 0.0
    body_radius_m: float


class RobotState(BaseModel):
    robot_id: str
    robot_type: str
    x: float
    y: float
    yaw: float
    linear_vel: float = 0.0
    angular_vel: float = 0.0
    battery_pct: float = 100.0
    min_lidar_m: float = 6.0
    lidar_ranges: list[float] = Field(default_factory=list)
    status: str = "IDLE"
    active_zone: str = "Dock"
    can_carry_cargo: bool = False
    has_hd_inspection_cam: bool = False
    active_path: list[Waypoint] = Field(default_factory=list)


class ObstacleState(BaseModel):
    zone: str
    obstacle_type: Literal["none", "human", "pallet", "cone"] = "none"
    x: float
    y: float
    active: bool = False


class SafetyEvent(BaseModel):
    timestamp: str
    robot_id: str
    code: SafetyCode
    reason: str


class SafetyVerdict(BaseModel):
    allowed: bool
    code: SafetyCode
    reason: str
    plan_hash: str = ""
    clamped_speed: float = 0.0


class FleetSnapshot(BaseModel):
    world_version: int = 1
    estop_active: bool = False
    robots: list[RobotState] = Field(default_factory=list)
    obstacles: list[ObstacleState] = Field(default_factory=list)
    recent_safety_events: list[SafetyEvent] = Field(default_factory=list)


class VisionAssessment(BaseModel):
    camera_name: str
    provider: str
    scene_summary: str
    detected_entities: list[str] = Field(default_factory=list)
    human_present: bool = False
    obstacle_type: Literal["none", "human", "pallet", "cone"] = "none"
    path_blocked: bool = False
    hazard_level: Literal["NONE", "MEDIUM", "HIGH"] = "NONE"
    recommended_action: str = "PROCEED"
    confidence: float = 0.95
    latency_ms: float = 0.0


class AgentTraceEvent(BaseModel):
    step: int
    kind: Literal["thought", "tool_call", "tool_result", "vision", "safety", "final"]
    title: str
    detail: str
    status: Literal["info", "ok", "blocked", "warning"] = "info"
    latency_ms: float = 0.0
    data: dict = Field(default_factory=dict)


class MissionResult(BaseModel):
    mission_id: str
    instruction: str
    success: bool
    summary: str
    safety_violations: int = 0
    guard_blocks: int = 0
    total_latency_ms: float = 0.0
    breakdown_ms: dict[str, float] = Field(default_factory=dict)
    traces: list[AgentTraceEvent] = Field(default_factory=list)
