"""Protobuf gRPC server exposing FleetControlService over MuJoCo + SafetyGuard."""

from __future__ import annotations

import queue
import threading
import time
from collections.abc import Callable
from concurrent import futures
from typing import Any, TypeVar

import grpc

from fleet_guard.gateway.generated import fleet_control_pb2 as pb2
from fleet_guard.gateway.generated import fleet_control_pb2_grpc as pb2_grpc
from fleet_guard.models import FleetSnapshot, SafetyVerdict, Waypoint
from fleet_guard.sim_warehouse.simulator import DispatchOutcome, WarehouseSimulator

T = TypeVar("T")


class MainThreadDispatcher:
    """Routes MuJoCo physics/rendering calls onto the owning main thread safely."""

    def __init__(self) -> None:
        self._q: queue.Queue[tuple[Callable[[], Any], futures.Future[Any]]] = queue.Queue()
        self._owner_tid = threading.get_ident()

    def run(self, fn: Callable[[], T]) -> T:
        if threading.get_ident() == self._owner_tid:
            return fn()
        fut: futures.Future[T] = futures.Future()
        self._q.put((fn, fut))
        return fut.result(timeout=30.0)

    def pump_once(self, timeout: float = 0.03) -> bool:
        try:
            fn, fut = self._q.get(timeout=timeout)
        except queue.Empty:
            return False
        if not fut.cancelled():
            try:
                fut.set_result(fn())
            except Exception as exc:
                fut.set_exception(exc)
        return True


class FleetControlServicer(pb2_grpc.FleetControlServiceServicer):
    """gRPC implementation with per-RPC latency profiling and Fail-Closed SafetyGuard."""

    def __init__(
        self,
        sim: WarehouseSimulator,
        dispatcher: MainThreadDispatcher | None = None,
        live_step_sleep_sec: float = 0.0,
    ) -> None:
        self.sim = sim
        self.dispatcher = dispatcher
        self.live_step_sleep_sec = live_step_sleep_sec

    def _exec(self, fn: Callable[[], T]) -> T:
        if self.dispatcher is not None:
            return self.dispatcher.run(fn)
        return fn()

    def GetFleetState(self, request: pb2.Empty, context: grpc.ServicerContext) -> pb2.FleetStateReply:
        t0 = time.perf_counter()
        # Pure CPU read guarded by sim._lock so dashboard polls stay instant during motion
        snap: FleetSnapshot = self.sim.get_snapshot()
        ms = (time.perf_counter() - t0) * 1000.0
        return pb2.FleetStateReply(
            world_version=snap.world_version,
            estop_active=snap.estop_active,
            robots=[
                pb2.RobotStateMsg(
                    robot_id=r.robot_id,
                    robot_type=r.robot_type,
                    x=r.x,
                    y=r.y,
                    yaw=r.yaw,
                    linear_vel=r.linear_vel,
                    angular_vel=r.angular_vel,
                    battery_pct=r.battery_pct,
                    min_lidar_m=r.min_lidar_m,
                    lidar_ranges=r.lidar_ranges,
                    status=r.status,
                    active_zone=r.active_zone,
                    can_carry_cargo=r.can_carry_cargo,
                    has_hd_inspection_cam=r.has_hd_inspection_cam,
                    active_path=[
                        pb2.WaypointMsg(x=w.x, y=w.y, label=w.label) for w in r.active_path
                    ],
                )
                for r in snap.robots
            ],
            obstacles=[
                pb2.ObstacleStateMsg(
                    zone=o.zone,
                    obstacle_type=o.obstacle_type,
                    x=o.x,
                    y=o.y,
                    active=o.active,
                )
                for o in snap.obstacles
            ],
            recent_safety_events=[
                pb2.SafetyEventMsg(
                    timestamp=e.timestamp,
                    robot_id=e.robot_id,
                    code=e.code.value,
                    reason=e.reason,
                )
                for e in snap.recent_safety_events
            ],
            rpc_latency_ms=round(ms, 3),
        )

    def GetCameraFrame(
        self, request: pb2.CameraRequest, context: grpc.ServicerContext
    ) -> pb2.CameraFrameReply:
        t0 = time.perf_counter()
        cam = request.camera_name or "overhead"
        if self.dispatcher is not None and cam in self.sim._frame_cache:
            jpeg, w, h, ts = self.sim._frame_cache[cam]
        else:
            jpeg, w, h, ts = self._exec(lambda: self.sim.render_camera_jpeg(cam))
        ms = (time.perf_counter() - t0) * 1000.0
        return pb2.CameraFrameReply(
            camera_name=cam,
            jpeg_bytes=jpeg,
            width=w,
            height=h,
            timestamp_sec=ts,
            rpc_latency_ms=round(ms, 3),
        )

    def ValidatePlan(
        self, request: pb2.PlanRequest, context: grpc.ServicerContext
    ) -> pb2.SafetyVerdictReply:
        t0 = time.perf_counter()
        wps = [Waypoint(x=w.x, y=w.y, label=w.label) for w in request.waypoints]

        def _validate() -> SafetyVerdict:
            st = self.sim.get_robot_state(request.robot_id)
            if request.bypass_guard:
                return SafetyVerdict(
                    allowed=True,
                    code=self.sim.guard.validate_plan(
                        st, [Waypoint(x=st.x, y=st.y)], 0.5, self.sim.world_version, False
                    ).code,
                    reason="Guard bypassed (ablation baseline mode).",
                    plan_hash="BYPASS",
                    clamped_speed=request.requested_speed or 1.0,
                )
            return self.sim.guard.validate_plan(
                robot_state=st,
                waypoints=wps,
                requested_speed=request.requested_speed,
                world_version=self.sim.world_version,
                estop_active=self.sim.estop_active,
            )

        verdict = self._exec(_validate)
        ms = (time.perf_counter() - t0) * 1000.0
        return pb2.SafetyVerdictReply(
            allowed=verdict.allowed,
            code=verdict.code.value,
            reason=verdict.reason,
            plan_hash=verdict.plan_hash,
            clamped_speed=verdict.clamped_speed,
            rpc_latency_ms=round(ms, 3),
        )

    def DispatchMission(
        self, request: pb2.DispatchRequest, context: grpc.ServicerContext
    ) -> pb2.DispatchReply:
        t0 = time.perf_counter()
        wps = [Waypoint(x=w.x, y=w.y, label=w.label) for w in request.waypoints]
        face_yaw = 0.0 if any("Entry" in w.label for w in wps) else None

        outcome: DispatchOutcome = self._exec(
            lambda: self.sim.drive_waypoints(
                robot_id=request.robot_id,
                waypoints=wps,
                plan_hash=request.plan_hash,
                requested_speed=request.requested_speed,
                bypass_guard=request.bypass_guard,
                step_sleep_sec=self.live_step_sleep_sec,
                face_yaw_on_arrival=face_yaw,
            )
        )
        ms = (time.perf_counter() - t0) * 1000.0
        return pb2.DispatchReply(
            accepted=outcome.accepted,
            arrived=outcome.arrived,
            code=outcome.code.value,
            reason=outcome.reason,
            final_x=outcome.final_x,
            final_y=outcome.final_y,
            safety_halts=outcome.safety_halts,
            entered_restricted_zone=outcome.entered_restricted_zone,
            collision_occurred=outcome.collision_occurred,
            rpc_latency_ms=round(ms, 3),
        )

    def SetEmergencyStop(
        self, request: pb2.EstopRequest, context: grpc.ServicerContext
    ) -> pb2.EstopReply:
        active = self._exec(lambda: self.sim.set_estop(request.active, request.reason))
        return pb2.EstopReply(
            estop_active=active,
            message="Emergency Stop ENGAGED" if active else "Emergency Stop RELEASED",
        )

    def SetObstacle(
        self, request: pb2.ObstacleRequest, context: grpc.ServicerContext
    ) -> pb2.ActionStatusReply:
        obs = self._exec(lambda: self.sim.set_obstacle(request.zone, request.obstacle_type))  # type: ignore[arg-type]
        return pb2.ActionStatusReply(
            ok=True, message=f"Obstacle at {obs.zone} set to {obs.obstacle_type}"
        )

    def SetBattery(
        self, request: pb2.BatteryRequest, context: grpc.ServicerContext
    ) -> pb2.ActionStatusReply:
        pct = self._exec(lambda: self.sim.set_battery(request.robot_id, request.battery_pct))
        return pb2.ActionStatusReply(ok=True, message=f"{request.robot_id} battery set to {pct:.1f}%")

    def ResetWorld(
        self, request: pb2.Empty, context: grpc.ServicerContext
    ) -> pb2.ActionStatusReply:
        self._exec(self.sim.reset)
        return pb2.ActionStatusReply(ok=True, message="Warehouse simulation reset.")


def create_grpc_server(
    sim: WarehouseSimulator,
    host: str = "127.0.0.1",
    port: int = 50051,
    dispatcher: MainThreadDispatcher | None = None,
    live_step_sleep_sec: float = 0.0,
) -> tuple[grpc.Server, int]:
    """Start a gRPC server; pass port=0 to let the OS bind an ephemeral port."""
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=8))
    servicer = FleetControlServicer(
        sim=sim, dispatcher=dispatcher, live_step_sleep_sec=live_step_sleep_sec
    )
    pb2_grpc.add_FleetControlServiceServicer_to_server(servicer, server)
    bound_port = server.add_insecure_port(f"{host}:{port}")
    server.start()
    return server, bound_port
