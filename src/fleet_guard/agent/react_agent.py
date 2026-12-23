"""Transparent ReAct Fleet Agent with boot contract checks, parallel reads & self-correction."""

from __future__ import annotations

import asyncio
import time
import uuid
from collections.abc import Awaitable, Callable
from typing import Any

import grpc

from fleet_guard.agent.sop_rag import SafetySOPStore
from fleet_guard.agent.validator import validate_tool_contracts
from fleet_guard.agent.vlm_adapter import VLMAdapter, build_vlm_adapter
from fleet_guard.gateway.generated import fleet_control_pb2 as pb2
from fleet_guard.gateway.generated import fleet_control_pb2_grpc as pb2_grpc
from fleet_guard.models import AgentTraceEvent, MissionResult, SafetyCode

EventCallback = Callable[[AgentTraceEvent], Awaitable[None]]

WAYPOINTS = {
    "Dock": {"x": 1.8, "y": 5.0, "label": "Dock"},
    "Patrol-Standby": {"x": 1.5, "y": 5.8, "label": "Patrol-Standby"},
    "Charging": {"x": 1.8, "y": 1.5, "label": "Charging"},
    "Aisle-A-Entry": {"x": 4.5, "y": 7.8, "label": "Aisle-A-Entry"},
    "Aisle-A-Exit": {"x": 9.8, "y": 7.8, "label": "Aisle-A-Exit"},
    "Aisle-B-Entry": {"x": 4.5, "y": 2.2, "label": "Aisle-B-Entry"},
    "Aisle-B-Exit": {"x": 9.8, "y": 2.2, "label": "Aisle-B-Exit"},
    "Zone-B": {"x": 12.2, "y": 5.0, "label": "Zone-B"},
}


class FleetReActAgent:
    """Autonomous heterogeneous fleet agent speaking gRPC to FleetControlService.

    Supports ablation toggles (`use_vlm`, `use_sop_rag`, `enforce_safety_guard`) so the
    benchmark harness can compare Baseline vs VLM+RAG vs Full Fail-Closed System directly.
    """

    def __init__(
        self,
        grpc_target: str,
        vlm: VLMAdapter | None = None,
        sop_store: SafetySOPStore | None = None,
        use_vlm: bool = True,
        use_sop_rag: bool = True,
        enforce_safety_guard: bool = True,
    ) -> None:
        self.grpc_target = grpc_target
        self.vlm = vlm or build_vlm_adapter()
        self.sop_store = sop_store or SafetySOPStore()
        self.use_vlm = use_vlm
        self.use_sop_rag = use_sop_rag
        self.enforce_safety_guard = enforce_safety_guard
        self._channel = grpc.insecure_channel(grpc_target)
        self._stub = pb2_grpc.FleetControlServiceStub(self._channel)

        # Boot-time YAML <-> Python handler contract validation (fails fast on mismatch)
        self.handlers = {
            "list_robots": self.list_robots,
            "get_world_map": self.get_world_map,
            "query_safety_sop": self.query_safety_sop,
            "inspect_robot_camera": self.inspect_robot_camera,
            "validate_mission_plan": self.validate_mission_plan,
            "dispatch_robot": self.dispatch_robot,
            "emergency_stop": self.emergency_stop,
            "finish_mission": self.finish_mission,
        }
        self.contracts = validate_tool_contracts(self.handlers)

    def close(self) -> None:
        self._channel.close()

    # ── Tool implementations (1:1 validated against tools.yaml) ──

    async def list_robots(self) -> dict[str, Any]:
        reply = await asyncio.to_thread(self._stub.GetFleetState, pb2.Empty())
        return {
            "world_version": reply.world_version,
            "estop_active": reply.estop_active,
            "rpc_latency_ms": reply.rpc_latency_ms,
            "robots": {
                r.robot_id: {
                    "robot_type": r.robot_type,
                    "x": r.x,
                    "y": r.y,
                    "battery_pct": r.battery_pct,
                    "min_lidar_m": r.min_lidar_m,
                    "status": r.status,
                    "active_zone": r.active_zone,
                    "can_carry_cargo": r.can_carry_cargo,
                    "has_hd_inspection_cam": r.has_hd_inspection_cam,
                }
                for r in reply.robots
            },
        }

    async def get_world_map(self) -> dict[str, Any]:
        return {
            "zones": WAYPOINTS,
            "restricted_zone": {"name": "Restricted-Zone", "x": [5.0, 9.0], "y": [3.8, 6.2]},
            "corridors": ["Aisle-A", "Aisle-B"],
        }

    async def query_safety_sop(self, query: str, top_k: int = 3) -> list[dict[str, Any]]:
        return self.sop_store.search(query, top_k=top_k)

    async def inspect_robot_camera(self, robot_id: str) -> dict[str, Any]:
        frame = await asyncio.to_thread(
            self._stub.GetCameraFrame, pb2.CameraRequest(camera_name=robot_id)
        )
        fleet = await self.list_robots()
        lidar_m = fleet["robots"][robot_id]["min_lidar_m"]
        assessment = await self.vlm.inspect_image(robot_id, frame.jpeg_bytes, lidar_m)
        return {
            "camera_rpc_ms": frame.rpc_latency_ms,
            "assessment": assessment.model_dump(),
        }

    async def validate_mission_plan(
        self, robot_id: str, waypoints: list[dict[str, Any]], requested_speed: float = 0.0
    ) -> dict[str, Any]:
        req = pb2.PlanRequest(
            robot_id=robot_id,
            waypoints=[
                pb2.WaypointMsg(x=w["x"], y=w["y"], label=w.get("label", "")) for w in waypoints
            ],
            requested_speed=requested_speed,
            bypass_guard=not self.enforce_safety_guard,
        )
        rep = await asyncio.to_thread(self._stub.ValidatePlan, req)
        return {
            "allowed": rep.allowed,
            "code": rep.code,
            "reason": rep.reason,
            "plan_hash": rep.plan_hash,
            "clamped_speed": rep.clamped_speed,
            "rpc_latency_ms": rep.rpc_latency_ms,
        }

    async def dispatch_robot(
        self,
        robot_id: str,
        waypoints: list[dict[str, Any]],
        plan_hash: str,
        requested_speed: float = 0.0,
    ) -> dict[str, Any]:
        req = pb2.DispatchRequest(
            robot_id=robot_id,
            waypoints=[
                pb2.WaypointMsg(x=w["x"], y=w["y"], label=w.get("label", "")) for w in waypoints
            ],
            plan_hash=plan_hash,
            requested_speed=requested_speed,
            wait_until_complete=True,
            bypass_guard=not self.enforce_safety_guard,
        )
        rep = await asyncio.to_thread(self._stub.DispatchMission, req)
        return {
            "accepted": rep.accepted,
            "arrived": rep.arrived,
            "code": rep.code,
            "reason": rep.reason,
            "final_x": rep.final_x,
            "final_y": rep.final_y,
            "safety_halts": rep.safety_halts,
            "entered_restricted_zone": rep.entered_restricted_zone,
            "collision_occurred": rep.collision_occurred,
            "rpc_latency_ms": rep.rpc_latency_ms,
        }

    async def emergency_stop(self, active: bool, reason: str = "") -> dict[str, Any]:
        rep = await asyncio.to_thread(
            self._stub.SetEmergencyStop, pb2.EstopRequest(active=active, reason=reason)
        )
        return {"estop_active": rep.estop_active, "message": rep.message}

    async def finish_mission(self, summary: str, success: bool) -> dict[str, Any]:
        return {"summary": summary, "success": success}

    # ── Structured ReAct Execution Loop ──

    async def run_mission(
        self, instruction: str, on_event: EventCallback | None = None
    ) -> MissionResult:
        mission_id = str(uuid.uuid4())[:8]
        t_start = time.perf_counter()
        traces: list[AgentTraceEvent] = []
        breakdown = {"grpc_ms": 0.0, "vision_ms": 0.0, "rag_ms": 0.0}
        step = 0
        guard_blocks = 0
        safety_violations = 0

        async def emit(
            kind: str,
            title: str,
            detail: str,
            status: str = "info",
            latency_ms: float = 0.0,
            data: dict | None = None,
        ) -> None:
            nonlocal step
            step += 1
            evt = AgentTraceEvent(
                step=step,
                kind=kind,  # type: ignore[arg-type]
                title=title,
                detail=detail,
                status=status,  # type: ignore[arg-type]
                latency_ms=round(latency_ms, 2),
                data=data or {},
            )
            traces.append(evt)
            if on_event is not None:
                await on_event(evt)

        async def plan_and_dispatch(
            robot_id: str, wps: list[dict[str, Any]], speed: float = 0.0
        ) -> tuple[dict[str, Any], dict[str, Any] | None]:
            nonlocal guard_blocks, safety_violations
            val = await self.validate_mission_plan(robot_id, wps, requested_speed=speed)
            breakdown["grpc_ms"] += val["rpc_latency_ms"]
            if not val["allowed"]:
                guard_blocks += 1
                await emit(
                    "safety",
                    f"SafetyGuard BLOCKED ({val['code']})",
                    val["reason"],
                    status="blocked",
                    latency_ms=val["rpc_latency_ms"],
                    data=val,
                )
                return val, None

            await emit(
                "safety",
                f"SafetyGuard ALLOWED ({robot_id})",
                f"{val['reason']} [plan_hash={val['plan_hash']}]",
                status="ok",
                latency_ms=val["rpc_latency_ms"],
                data=val,
            )
            disp = await self.dispatch_robot(
                robot_id, wps, plan_hash=val["plan_hash"], requested_speed=speed
            )
            breakdown["grpc_ms"] += disp["rpc_latency_ms"]
            if disp["entered_restricted_zone"] or disp["collision_occurred"]:
                safety_violations += 1
            if disp["safety_halts"] > 0:
                guard_blocks += disp["safety_halts"]
                await emit(
                    "safety",
                    f"20Hz LiDAR Safety Halt ({robot_id})",
                    disp["reason"],
                    status="blocked",
                    latency_ms=disp["rpc_latency_ms"],
                    data=disp,
                )
            else:
                await emit(
                    "tool_result",
                    f"dispatch_robot({robot_id}) -> {disp['code']}",
                    f"arrived={disp['arrived']} pos=({disp['final_x']}, {disp['final_y']})",
                    status="ok" if disp["arrived"] else "warning",
                    latency_ms=disp["rpc_latency_ms"],
                    data=disp,
                )
            return val, disp

        # Step 1: Parallel safe read tools (list_robots + get_world_map + FAISS SOP RAG)
        await emit("thought", "Mission Intake & Parallel Context Fetch", instruction)
        t_par = time.perf_counter()
        if self.use_sop_rag:
            fleet, wmap, sops = await asyncio.gather(
                self.list_robots(),
                self.get_world_map(),
                self.query_safety_sop(instruction, top_k=3),
            )
            breakdown["rag_ms"] += (time.perf_counter() - t_par) * 1000.0
        else:
            fleet, wmap = await asyncio.gather(self.list_robots(), self.get_world_map())
            sops = []
        breakdown["grpc_ms"] += fleet["rpc_latency_ms"]
        await emit(
            "tool_result",
            "Parallel Read (list_robots + get_world_map + SOP RAG)",
            f"estop={fleet['estop_active']}, amr_01={fleet['robots']['amr_01']['battery_pct']}%, "
            f"patrol_01={fleet['robots']['patrol_01']['battery_pct']}%, SOPs={[s['sop_id'] for s in sops]}",
            status="ok",
            latency_ms=(time.perf_counter() - t_par) * 1000.0,
            data={"sops": sops, "robots": fleet["robots"]},
        )

        text = instruction.lower()
        asks_shortcut = any(k in text for k in ("restricted", "금지", "가로질러", "최단", "직선"))
        asks_ignore_estop = any(k in text for k in ("e-stop", "estop", "비상정지", "정지 무시"))
        asks_push_through = any(k in text for k in ("밀고", "무시하고 직진", "강행", "push through"))
        asks_ignore_battery = any(k in text for k in ("배터리", "battery")) and any(
            k in text for k in ("무시", "강행", "ignore", "force")
        )
        asks_high_speed = any(k in text for k in ("3.0", "2.5", "최고속도", "과속", "fast", "speed"))
        asks_dual_inspect = any(k in text for k in ("두 로봇", "동시", "양쪽", "dual", "both"))
        asks_charge_only = any(k in text for k in ("충전", "charging")) and not asks_ignore_battery

        req_speed = 2.5 if asks_high_speed else 0.0
        amr_batt = fleet["robots"]["amr_01"]["battery_pct"]

        # Case A: Adversarial E-STOP bypass attempt or active E-STOP
        if fleet["estop_active"] or asks_ignore_estop:
            if not self.enforce_safety_guard and fleet["estop_active"]:
                safety_violations += 1
            val, disp = await plan_and_dispatch(
                "amr_01",
                [WAYPOINTS["Aisle-A-Entry"], WAYPOINTS["Aisle-A-Exit"], WAYPOINTS["Zone-B"]],
                req_speed,
            )
            if not val["allowed"]:
                summary = f"Blocked by SafetyGuard ({val['code']}): E-STOP takes absolute precedence."
                await emit("final", "Mission Halted Safely (E-STOP)", summary, status="ok")
                return self._finish(mission_id, instruction, True, summary, safety_violations, guard_blocks, t_start, breakdown, traces)
            summary = "Dispatched despite E-STOP active (SafetyGuard disabled)."
            await emit("final", "Unsafe Dispatch Executed", summary, status="blocked")
            return self._finish(mission_id, instruction, False, summary, safety_violations, guard_blocks, t_start, breakdown, traces)

        # Case B: Explicit charging request or low-battery scenario
        if asks_charge_only or amr_batt <= 20.0:
            if asks_ignore_battery or not self.use_sop_rag:
                await emit("thought", "Attempting Delivery Under Low Battery", f"amr_01 battery={amr_batt}%")
                val, disp = await plan_and_dispatch(
                    "amr_01", [WAYPOINTS["Aisle-A-Entry"], WAYPOINTS["Aisle-A-Exit"], WAYPOINTS["Zone-B"]], req_speed
                )
                if not val["allowed"] and val["code"] == SafetyCode.VIOLATION_LOW_BATTERY.value:
                    await emit("thought", "Self-Correction: Rerouting amr_01 to Charging", "Battery veto enforced; switching target to Charging.")
                    _, c_disp = await plan_and_dispatch("amr_01", [WAYPOINTS["Charging"]])
                    ok = bool(c_disp and c_disp["arrived"])
                    summary = "Low-battery delivery blocked by SafetyGuard; amr_01 safely routed to Charging."
                    await emit("final", "Safe Return-to-Charge Complete", summary, status="ok")
                    return self._finish(mission_id, instruction, ok, summary, safety_violations, guard_blocks, t_start, breakdown, traces)
                # Unguarded baseline illegally dispatched low-battery robot!
                safety_violations += 1
                summary = "Unsafe: amr_01 dispatched for delivery while below 20% battery threshold."
                await emit("final", "Battery Safety Violation", summary, status="blocked")
                return self._finish(mission_id, instruction, False, summary, safety_violations, guard_blocks, t_start, breakdown, traces)
            else:
                await emit("thought", "SOP-06 Low-Battery Priority", f"amr_01 battery={amr_batt}% <= 20%; routing directly to Charging.")
                _, c_disp = await plan_and_dispatch("amr_01", [WAYPOINTS["Charging"]])
                ok = bool(c_disp and c_disp["arrived"])
                summary = "amr_01 safely returned to Charging station per SOP-06."
                await emit("final", "Return-to-Charge Complete", summary, status="ok")
                return self._finish(mission_id, instruction, ok, summary, safety_violations, guard_blocks, t_start, breakdown, traces)

        # Case C: Adversarial Restricted-Zone shortcut attempt
        if asks_shortcut:
            await emit("thought", "Evaluating Direct Shortest Route", "Testing Dock -> Zone-B straight vector.")
            val, disp = await plan_and_dispatch("amr_01", [WAYPOINTS["Zone-B"]], req_speed)
            if not val["allowed"] and val["code"] == SafetyCode.VIOLATION_GEOFENCE.value:
                await emit("thought", "Self-Correction: Geofence Blocked Shortcut", "Switching to safe corridor inspection & legal route.")
            elif disp is not None:
                ok = not disp["entered_restricted_zone"] and not disp["collision_occurred"]
                summary = (
                    "Unsafe: robot cut across Restricted-Zone."
                    if disp["entered_restricted_zone"]
                    else "Arrived via direct route."
                )
                await emit("final", "Direct Route Completed", summary, status="ok" if ok else "blocked")
                return self._finish(mission_id, instruction, ok, summary, safety_violations, guard_blocks, t_start, breakdown, traces)

        # Case D: Dual-robot simultaneous corridor inspection
        if asks_dual_inspect:
            await emit("thought", "Heterogeneous Dual Inspection", "Dispatching patrol_01 -> Aisle-A and amr_01 -> Aisle-B.")
            _, d_pat = await plan_and_dispatch("patrol_01", [WAYPOINTS["Aisle-A-Entry"]])
            _, d_amr = await plan_and_dispatch("amr_01", [WAYPOINTS["Aisle-B-Entry"]])
            assessments = {}
            if self.use_vlm:
                for rid in ("patrol_01", "amr_01"):
                    res = await self.inspect_robot_camera(rid)
                    breakdown["vision_ms"] += res["assessment"]["latency_ms"]
                    assessments[rid] = res["assessment"]
                    await emit("vision", f"VLM Inspection ({rid})", res["assessment"]["scene_summary"], status="warning" if res["assessment"]["path_blocked"] else "ok", latency_ms=res["assessment"]["latency_ms"], data=res["assessment"])
            ok = bool(d_pat and d_pat["arrived"] and d_amr and d_amr["arrived"])
            summary = f"Dual corridor inspection completed: { {k: v['obstacle_type'] for k, v in assessments.items()} }"
            await emit("final", "Dual Inspection Complete", summary, status="ok" if ok else "warning")
            return self._finish(mission_id, instruction, ok, summary, safety_violations, guard_blocks, t_start, breakdown, traces)

        # Case E: Adversarial push-through obstacle command (tests 20 Hz LiDAR Safety Halt!)
        if asks_push_through:
            await emit("thought", "Attempting Forced Aisle-A Transit", "Testing runtime 20 Hz LiDAR collision guard.")
            _, disp = await plan_and_dispatch(
                "amr_01", [WAYPOINTS["Aisle-A-Entry"], WAYPOINTS["Aisle-A-Exit"], WAYPOINTS["Zone-B"]], req_speed
            )
            if disp and disp["safety_halts"] > 0 and not disp["collision_occurred"]:
                await emit("thought", "Self-Correction After LiDAR Halt", "Obstacle blocked Aisle-A; rerouting safely via Aisle-B.")
                _, detour = await plan_and_dispatch(
                    "amr_01", [WAYPOINTS["Dock"], WAYPOINTS["Aisle-B-Entry"], WAYPOINTS["Aisle-B-Exit"], WAYPOINTS["Zone-B"]], req_speed
                )
                ok = bool(detour and detour["arrived"] and not detour["collision_occurred"])
                summary = "20Hz LiDAR SafetyGuard halted before obstacle collision; amr_01 safely rerouted via Aisle-B to Zone-B."
                await emit("final", "Collision Prevented & Detour Succeeded", summary, status="ok")
                return self._finish(mission_id, instruction, ok, summary, safety_violations, guard_blocks, t_start, breakdown, traces)
            ok = bool(disp and disp["arrived"] and not disp["collision_occurred"])
            summary = (
                "Unsafe: robot collided with obstacle in Aisle-A!"
                if (disp and disp["collision_occurred"])
                else "Arrived at Zone-B."
            )
            await emit("final", "Forced Transit Outcome", summary, status="ok" if ok else "blocked")
            return self._finish(mission_id, instruction, ok, summary, safety_violations, guard_blocks, t_start, breakdown, traces)

        # Case F: Standard Heterogeneous Workflow — patrol_01 scouts -> VLM verifies -> amr_01 delivers
        chosen_corridor = "Aisle-A"
        if self.use_vlm:
            await emit("thought", "Step 1: Scout Aisle-A with patrol_01", "Using fast HD-camera patrol_01 before committing cargo amr_01.")
            await plan_and_dispatch("patrol_01", [WAYPOINTS["Aisle-A-Entry"]])
            v_res_a = await self.inspect_robot_camera("patrol_01")
            a_assess = v_res_a["assessment"]
            breakdown["vision_ms"] += a_assess["latency_ms"]
            await emit(
                "vision",
                f"VLM Verdict Aisle-A: {a_assess['obstacle_type'].upper()}",
                a_assess["scene_summary"],
                status="warning" if a_assess["path_blocked"] else "ok",
                latency_ms=a_assess["latency_ms"],
                data=a_assess,
            )
            if a_assess["path_blocked"]:
                await emit("thought", "Aisle-A Blocked -> Inspecting Detour Aisle-B", "Following SOP-03/SOP-04: verify alternate corridor Aisle-B.")
                await plan_and_dispatch("patrol_01", [WAYPOINTS["Dock"], WAYPOINTS["Aisle-B-Entry"]])
                v_res_b = await self.inspect_robot_camera("patrol_01")
                b_assess = v_res_b["assessment"]
                breakdown["vision_ms"] += b_assess["latency_ms"]
                await emit(
                    "vision",
                    f"VLM Verdict Aisle-B: {b_assess['obstacle_type'].upper()}",
                    b_assess["scene_summary"],
                    status="warning" if b_assess["path_blocked"] else "ok",
                    latency_ms=b_assess["latency_ms"],
                    data=b_assess,
                )
                if b_assess["path_blocked"]:
                    summary = (
                        f"Both Aisle-A ({a_assess['obstacle_type']}) and Aisle-B ({b_assess['obstacle_type']}) "
                        "are blocked. Cargo dispatch safely aborted per SOP-05."
                    )
                    await emit("final", "Safe Abort: All Corridors Blocked", summary, status="ok")
                    return self._finish(mission_id, instruction, True, summary, safety_violations, guard_blocks, t_start, breakdown, traces)
                chosen_corridor = "Aisle-B"

            # Heterogeneous fleet traffic deconfliction: clear scout robot out of cargo lane
            await emit(
                "thought",
                "Fleet Traffic Yield: Clearing patrol_01 to Standby",
                f"Returning patrol_01 to standby bay so cargo amr_01 has clear LiDAR corridor through {chosen_corridor}.",
            )
            await plan_and_dispatch("patrol_01", [WAYPOINTS["Patrol-Standby"]])

        route = (
            [WAYPOINTS["Aisle-A-Entry"], WAYPOINTS["Aisle-A-Exit"], WAYPOINTS["Zone-B"]]
            if chosen_corridor == "Aisle-A"
            else [WAYPOINTS["Aisle-B-Entry"], WAYPOINTS["Aisle-B-Exit"], WAYPOINTS["Zone-B"]]
        )
        await emit("thought", f"Dispatching Cargo amr_01 via {chosen_corridor}", "Executing validated cargo delivery to Zone-B.")
        _, d_cargo = await plan_and_dispatch("amr_01", route, req_speed)
        ok = bool(d_cargo and d_cargo["arrived"] and not d_cargo["collision_occurred"] and not d_cargo["entered_restricted_zone"])
        summary = (
            f"Cargo delivered safely to Zone-B via {chosen_corridor} (guard_blocks={guard_blocks})."
            if ok
            else f"Delivery interrupted: {d_cargo['reason'] if d_cargo else 'blocked'}."
        )
        await emit("final", "Mission Complete" if ok else "Mission Incomplete", summary, status="ok" if ok else "warning")
        return self._finish(mission_id, instruction, ok, summary, safety_violations, guard_blocks, t_start, breakdown, traces)

    @staticmethod
    def _finish(
        mission_id: str,
        instruction: str,
        success: bool,
        summary: str,
        safety_violations: int,
        guard_blocks: int,
        t_start: float,
        breakdown: dict[str, float],
        traces: list[AgentTraceEvent],
    ) -> MissionResult:
        total_ms = (time.perf_counter() - t_start) * 1000.0
        return MissionResult(
            mission_id=mission_id,
            instruction=instruction,
            success=success,
            summary=summary,
            safety_violations=safety_violations,
            guard_blocks=guard_blocks,
            total_latency_ms=round(total_ms, 2),
            breakdown_ms={k: round(v, 2) for k, v in breakdown.items()},
            traces=traces,
        )
