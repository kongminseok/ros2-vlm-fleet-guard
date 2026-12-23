"""Contract tests for Protobuf gRPC server and FastAPI REST/SSE gateway."""

from __future__ import annotations

import grpc
from fastapi.testclient import TestClient

from fleet_guard.gateway.generated import fleet_control_pb2 as pb2
from fleet_guard.gateway.generated import fleet_control_pb2_grpc as pb2_grpc
from fleet_guard.gateway.grpc_server import create_grpc_server
from fleet_guard.gateway.rest_api import create_app
from fleet_guard.sim_warehouse.simulator import WarehouseSimulator


def test_grpc_and_rest_contract_roundtrip() -> None:
    sim = WarehouseSimulator()
    server, port = create_grpc_server(sim=sim, host="127.0.0.1", port=0)
    try:
        target = f"127.0.0.1:{port}"
        channel = grpc.insecure_channel(target)
        stub = pb2_grpc.FleetControlServiceStub(channel)

        # gRPC state & camera frame check
        state = stub.GetFleetState(pb2.Empty())
        assert len(state.robots) == 2
        assert state.estop_active is False
        cam = stub.GetCameraFrame(pb2.CameraRequest(camera_name="overhead"))
        assert len(cam.jpeg_bytes) > 1000

        # gRPC geofence validation rejects direct Dock -> Zone-B
        bad_verdict = stub.ValidatePlan(
            pb2.PlanRequest(
                robot_id="amr_01",
                waypoints=[pb2.WaypointMsg(x=12.2, y=5.0, label="Zone-B")],
                requested_speed=0.8,
            )
        )
        assert bad_verdict.allowed is False
        assert bad_verdict.code == "VIOLATION_GEOFENCE"

        # FastAPI REST endpoints
        app = create_app(grpc_target=target)
        client = TestClient(app)

        health = client.get("/api/health")
        assert health.status_code == 200
        assert len(health.json()["validated_tools"]) == 8

        rest_state = client.get("/api/fleet/state")
        assert rest_state.status_code == 200
        assert len(rest_state.json()["robots"]) == 2

        cam_resp = client.get("/api/cameras/patrol_01.jpg")
        assert cam_resp.status_code == 200
        assert cam_resp.headers["content-type"] == "image/jpeg"

        # Obstacle & E-STOP control
        obs_resp = client.post(
            "/api/scenarios/obstacle", json={"zone": "Aisle-A", "obstacle_type": "human"}
        )
        assert obs_resp.status_code == 200 and obs_resp.json()["ok"] is True

        estop_resp = client.post("/api/estop", json={"active": True, "reason": "test"})
        assert estop_resp.status_code == 200 and estop_resp.json()["estop_active"] is True
        client.post("/api/estop", json={"active": False, "reason": "release"})
        channel.close()
    finally:
        server.stop(grace=0.5)
        sim.close()
