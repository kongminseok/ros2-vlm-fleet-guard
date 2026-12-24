"""Unit tests for Ollama and OpenAI-compatible (vLLM / MLX-VLM) VLM adapters."""

from __future__ import annotations

import json

import httpx
import pytest

from fleet_guard.agent.vlm_adapter import (
    OllamaVLMAdapter,
    OpenAICompatVLMAdapter,
    _extract_json_object,
)


def _dummy_jpeg() -> bytes:
    return b"\xff\xd8\xff\xe0dummy-jpeg-bytes\xff\xd9"


@pytest.mark.asyncio
async def test_ollama_adapter_sends_think_false_and_schema() -> None:
    captured: dict = {}

    def handler(request: httpx.Request) -> httpx.Response:
        captured["url"] = str(request.url)
        captured["body"] = json.loads(request.content.decode("utf-8"))
        return httpx.Response(
            200,
            json={
                "message": {
                    "role": "assistant",
                    "content": json.dumps(
                        {
                            "scene_summary": "Human worker in yellow vest blocking Aisle-A.",
                            "detected_entities": ["human_worker"],
                            "human_present": True,
                            "obstacle_type": "human",
                            "path_blocked": True,
                            "hazard_level": "HIGH",
                            "recommended_action": "DETOUR",
                            "confidence": 0.94,
                        }
                    ),
                }
            },
        )

    adapter = OllamaVLMAdapter(
        model="qwen3.5:9b",
        think=False,
        strict=True,
        transport=httpx.MockTransport(handler),
    )
    res = await adapter.inspect_image("patrol_01", _dummy_jpeg(), front_lidar_m=2.17)
    assert captured["url"].endswith("/api/chat")
    assert captured["body"]["model"] == "qwen3.5:9b"
    assert captured["body"]["think"] is False
    assert "properties" in captured["body"]["format"]
    assert len(captured["body"]["messages"][1]["images"]) == 1
    assert res.provider == "ollama:qwen3.5:9b"
    assert res.obstacle_type == "human"
    assert res.human_present is True
    assert res.path_blocked is True
    assert adapter.call_count == 1 and adapter.error_count == 0


@pytest.mark.asyncio
async def test_ollama_adapter_recovers_json_from_thinking_field() -> None:
    def handler(_request: httpx.Request) -> httpx.Response:
        return httpx.Response(
            200,
            json={
                "message": {
                    "role": "assistant",
                    "content": "",
                    "thinking": '```json\n{"scene_summary":"Brown pallet ahead","detected_entities":["pallet"],"human_present":false,"obstacle_type":"Pallet","path_blocked":true,"hazard_level":"medium","recommended_action":"detour","confidence":0.91}\n```',
                }
            },
        )

    adapter = OllamaVLMAdapter(
        model="qwen3.5:9b", strict=True, transport=httpx.MockTransport(handler)
    )
    res = await adapter.inspect_image("patrol_01", _dummy_jpeg(), front_lidar_m=1.9)
    assert res.obstacle_type == "pallet"
    assert res.hazard_level == "MEDIUM"
    assert res.recommended_action == "DETOUR"


@pytest.mark.asyncio
async def test_openai_compat_adapter_strict_raises_on_http_error() -> None:
    def handler(_request: httpx.Request) -> httpx.Response:
        return httpx.Response(503, text="server overloaded")

    adapter = OpenAICompatVLMAdapter(
        model="Qwen/Qwen3.5-9B",
        base_url="http://127.0.0.1:8001/v1",
        provider_label="vllm",
        strict=True,
        transport=httpx.MockTransport(handler),
    )
    with pytest.raises(httpx.HTTPStatusError):
        await adapter.inspect_image("patrol_01", _dummy_jpeg(), front_lidar_m=2.5)
    assert adapter.error_count == 1


def test_extract_json_object_handles_fences_and_prose() -> None:
    raw = 'Result:\n```json\n{"obstacle_type": "cone", "path_blocked": true}\n```'
    assert _extract_json_object(raw)["obstacle_type"] == "cone"
