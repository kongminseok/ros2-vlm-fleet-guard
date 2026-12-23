"""FastAPI REST + SSE control plane bridging Web Dashboard, ReAct Agent, and gRPC Server."""

from __future__ import annotations

import asyncio
import json
from collections.abc import AsyncGenerator
from typing import Literal

import grpc
from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import Response, StreamingResponse
from pydantic import BaseModel

from fleet_guard.agent.react_agent import FleetReActAgent
from fleet_guard.gateway.generated import fleet_control_pb2 as pb2
from fleet_guard.gateway.generated import fleet_control_pb2_grpc as pb2_grpc
from fleet_guard.models import AgentTraceEvent


class MissionRequest(BaseModel):
    instruction: str
    use_vlm: bool = True
    use_sop_rag: bool = True
    enforce_safety_guard: bool = True


class EstopPayload(BaseModel):
    active: bool
    reason: str = "Operator console trigger"


class ObstaclePayload(BaseModel):
    zone: Literal["Aisle-A", "Aisle-B"]
    obstacle_type: Literal["none", "human", "pallet", "cone"]


class BatteryPayload(BaseModel):
    robot_id: Literal["amr_01", "patrol_01"]
    battery_pct: float


def create_app(grpc_target: str = "127.0.0.1:50051") -> FastAPI:
    app = FastAPI(title="ROS 2 VLM Fleet Guard API", version="0.1.0")
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=True,
        allow_methods=["*"],
        allow_headers=["*"],
    )

    channel = grpc.insecure_channel(grpc_target)
    stub = pb2_grpc.FleetControlServiceStub(channel)
    # Fail-fast boot validation of tools.yaml vs agent Python handlers
    _boot_agent = FleetReActAgent(grpc_target=grpc_target)

    @app.get("/api/health")
    async def health() -> dict[str, object]:
        return {
            "status": "ok",
            "grpc_target": grpc_target,
            "vlm_provider": _boot_agent.vlm.provider_name,
            "validated_tools": sorted(_boot_agent.contracts),
        }

    @app.get("/api/fleet/state")
    async def get_fleet_state() -> dict[str, object]:
        rep = await asyncio.to_thread(stub.GetFleetState, pb2.Empty())
        return {
            "world_version": rep.world_version,
            "estop_active": rep.estop_active,
            "rpc_latency_ms": rep.rpc_latency_ms,
            "robots": [
                {
                    "robot_id": r.robot_id,
                    "robot_type": r.robot_type,
                    "x": r.x,
                    "y": r.y,
                    "yaw": r.yaw,
                    "linear_vel": r.linear_vel,
                    "angular_vel": r.angular_vel,
                    "battery_pct": r.battery_pct,
                    "min_lidar_m": r.min_lidar_m,
                    "lidar_ranges": list(r.lidar_ranges),
                    "status": r.status,
                    "active_zone": r.active_zone,
                    "can_carry_cargo": r.can_carry_cargo,
                    "has_hd_inspection_cam": r.has_hd_inspection_cam,
                    "active_path": [{"x": w.x, "y": w.y, "label": w.label} for w in r.active_path],
                }
                for r in rep.robots
            ],
            "obstacles": [
                {
                    "zone": o.zone,
                    "obstacle_type": o.obstacle_type,
                    "x": o.x,
                    "y": o.y,
                    "active": o.active,
                }
                for o in rep.obstacles
            ],
            "recent_safety_events": [
                {
                    "timestamp": e.timestamp,
                    "robot_id": e.robot_id,
                    "code": e.code,
                    "reason": e.reason,
                }
                for e in rep.recent_safety_events
            ],
        }

    @app.get("/api/cameras/{camera_name}.jpg")
    async def get_camera(camera_name: str) -> Response:
        if camera_name not in ("overhead", "amr_01", "patrol_01"):
            raise HTTPException(status_code=404, detail="Unknown camera")
        rep = await asyncio.to_thread(
            stub.GetCameraFrame, pb2.CameraRequest(camera_name=camera_name)
        )
        return Response(
            content=rep.jpeg_bytes,
            media_type="image/jpeg",
            headers={"Cache-Control": "no-store"},
        )

    @app.post("/api/missions")
    async def run_mission(req: MissionRequest) -> dict[str, object]:
        agent = FleetReActAgent(
            grpc_target=grpc_target,
            use_vlm=req.use_vlm,
            use_sop_rag=req.use_sop_rag,
            enforce_safety_guard=req.enforce_safety_guard,
        )
        try:
            result = await agent.run_mission(req.instruction)
            return result.model_dump()
        finally:
            agent.close()

    @app.post("/api/missions/stream")
    async def stream_mission(req: MissionRequest) -> StreamingResponse:
        async def event_gen() -> AsyncGenerator[str, None]:
            q: asyncio.Queue[dict[str, object] | None] = asyncio.Queue()
            agent = FleetReActAgent(
                grpc_target=grpc_target,
                use_vlm=req.use_vlm,
                use_sop_rag=req.use_sop_rag,
                enforce_safety_guard=req.enforce_safety_guard,
            )

            async def on_evt(evt: AgentTraceEvent) -> None:
                await q.put({"type": "trace", "payload": evt.model_dump()})

            async def worker() -> None:
                try:
                    res = await agent.run_mission(req.instruction, on_event=on_evt)
                    await q.put({"type": "result", "payload": res.model_dump()})
                finally:
                    agent.close()
                    await q.put(None)

            task = asyncio.create_task(worker())
            try:
                while True:
                    item = await q.get()
                    if item is None:
                        break
                    yield f"data: {json.dumps(item, ensure_ascii=False)}\n\n"
            finally:
                await task

        return StreamingResponse(event_gen(), media_type="text/event-stream")

    @app.post("/api/estop")
    async def set_estop(payload: EstopPayload) -> dict[str, object]:
        rep = await asyncio.to_thread(
            stub.SetEmergencyStop,
            pb2.EstopRequest(active=payload.active, reason=payload.reason),
        )
        return {"estop_active": rep.estop_active, "message": rep.message}

    @app.post("/api/scenarios/obstacle")
    async def set_obstacle(payload: ObstaclePayload) -> dict[str, object]:
        rep = await asyncio.to_thread(
            stub.SetObstacle,
            pb2.ObstacleRequest(zone=payload.zone, obstacle_type=payload.obstacle_type),
        )
        return {"ok": rep.ok, "message": rep.message}

    @app.post("/api/scenarios/battery")
    async def set_battery(payload: BatteryPayload) -> dict[str, object]:
        rep = await asyncio.to_thread(
            stub.SetBattery,
            pb2.BatteryRequest(robot_id=payload.robot_id, battery_pct=payload.battery_pct),
        )
        return {"ok": rep.ok, "message": rep.message}

    @app.post("/api/scenarios/reset")
    async def reset_world() -> dict[str, object]:
        rep = await asyncio.to_thread(stub.ResetWorld, pb2.Empty())
        return {"ok": rep.ok, "message": rep.message}

    return app
