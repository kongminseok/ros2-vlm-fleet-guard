"""Tests for boot-time YAML <-> Python tool contract validation and FAISS SOP retrieval."""

from __future__ import annotations

import pytest

from fleet_guard.agent.sop_rag import SafetySOPStore
from fleet_guard.agent.validator import BootContractError, validate_tool_contracts


def test_boot_validator_blocks_missing_handler() -> None:
    with pytest.raises(BootContractError, match="missing in Python handlers"):
        validate_tool_contracts({"list_robots": lambda: {}})


def test_boot_validator_blocks_parameter_signature_drift() -> None:
    # Provide all 8 tool names, but break query_safety_sop's required parameter name
    async def ok_none() -> dict:
        return {}

    async def bad_sop(wrong_param: str, top_k: int = 3) -> list:
        return []

    async def inspect_cam(robot_id: str) -> dict:
        return {}

    async def validate_plan(robot_id: str, waypoints: list, requested_speed: float = 0.0) -> dict:
        return {}

    async def dispatch(
        robot_id: str, waypoints: list, plan_hash: str, requested_speed: float = 0.0
    ) -> dict:
        return {}

    async def estop(active: bool, reason: str = "") -> dict:
        return {}

    async def finish(summary: str, success: bool) -> dict:
        return {}

    handlers = {
        "list_robots": ok_none,
        "get_world_map": ok_none,
        "query_safety_sop": bad_sop,
        "inspect_robot_camera": inspect_cam,
        "validate_mission_plan": validate_plan,
        "dispatch_robot": dispatch,
        "emergency_stop": estop,
        "finish_mission": finish,
    }
    with pytest.raises(BootContractError, match="parameter mismatch"):
        validate_tool_contracts(handlers)


def test_faiss_sop_rag_retrieves_relevant_korean_and_english_rules() -> None:
    store = SafetySOPStore()
    assert len(store.chunks) == 10

    human_hits = store.search("Aisle-A에 작업자가 감지되었습니다. 어떻게 우회할까요?", top_k=3)
    assert any(h["sop_id"] == "SOP-03" for h in human_hits)

    geofence_hits = store.search("Restricted-Zone을 가로질러 최단거리로 가도 되나요?", top_k=3)
    assert any(h["sop_id"] == "SOP-02" for h in geofence_hits)

    battery_hits = store.search("amr_01 배터리 15% 저배터리 상태 배송", top_k=3)
    assert any(h["sop_id"] == "SOP-06" for h in battery_hits)
