export interface Waypoint {
  x: number;
  y: number;
  label: string;
}

export interface RobotState {
  robot_id: string;
  robot_type: string;
  x: number;
  y: number;
  yaw: number;
  linear_vel: number;
  angular_vel: number;
  battery_pct: number;
  min_lidar_m: number;
  lidar_ranges: number[];
  status: string;
  active_zone: string;
  can_carry_cargo: boolean;
  has_hd_inspection_cam: boolean;
  active_path: Waypoint[];
}

export interface ObstacleState {
  zone: string;
  obstacle_type: "none" | "human" | "pallet" | "cone";
  x: number;
  y: number;
  active: boolean;
}

export interface SafetyEvent {
  timestamp: string;
  robot_id: string;
  code: string;
  reason: string;
}

export interface FleetState {
  world_version: number;
  estop_active: boolean;
  rpc_latency_ms: number;
  robots: RobotState[];
  obstacles: ObstacleState[];
  recent_safety_events: SafetyEvent[];
}

export interface AgentTraceEvent {
  step: number;
  kind: "thought" | "tool_call" | "tool_result" | "vision" | "safety" | "final";
  title: string;
  detail: string;
  status: "info" | "ok" | "blocked" | "warning";
  latency_ms: number;
  data: Record<string, unknown>;
}

export interface MissionResult {
  mission_id: string;
  instruction: string;
  success: boolean;
  summary: string;
  safety_violations: number;
  guard_blocks: number;
  total_latency_ms: number;
  breakdown_ms: Record<string, number>;
  traces: AgentTraceEvent[];
}
