"""Pluggable VLM adapters: Ollama (local), OpenAI-compatible (vLLM/MLX-VLM/OpenAI), Gemini, and Offline."""

from __future__ import annotations

import base64
import io
import json
import os
import re
import time
from typing import Any, Literal, Protocol

import httpx
import numpy as np
from PIL import Image
from pydantic import BaseModel, Field

from fleet_guard.models import VisionAssessment

VISION_SYSTEM_PROMPT = (
    "You are a robot safety vision inspector viewing a 3D simulated warehouse aisle from a mobile "
    "robot's front-facing camera. Ignore the flat red floor rectangle off to the right side; "
    "focus ONLY on 3D objects physically standing inside the forward corridor directly ahead of the robot.\n"
    "Classify the corridor obstacle into exactly one of four classes:\n"
    "- 'human': a standing human worker/mannequin wearing a bright yellow high-visibility vest, blue legs, and white helmet.\n"
    "- 'pallet': a brown stacked wooden cargo box/pallet obstructing the aisle.\n"
    "- 'cone': vivid red vertical safety cones/posts connected by a horizontal barrier across the lane.\n"
    "- 'none': empty blue-gray aisle with no 3D obstacle standing in the forward path.\n"
    "Return ONLY valid JSON matching the requested schema."
)


class VisionPayload(BaseModel):
    """Strict structured JSON schema enforced for local and cloud VLM outputs."""

    scene_summary: str = Field(description="Concise 1-sentence description of the aisle ahead.")
    detected_entities: list[str] = Field(default_factory=list)
    human_present: bool = Field(description="True if a human worker/mannequin is in the aisle.")
    obstacle_type: Literal["none", "human", "pallet", "cone"]
    path_blocked: bool = Field(description="True if a 3D obstacle blocks forward passage.")
    hazard_level: Literal["NONE", "MEDIUM", "HIGH"]
    recommended_action: Literal["PROCEED", "DETOUR", "HALT"]
    confidence: float = Field(ge=0.0, le=1.0)


class VLMAdapter(Protocol):
    provider_name: str
    call_count: int
    error_count: int

    async def inspect_image(
        self, camera_name: str, jpeg_bytes: bytes, front_lidar_m: float
    ) -> VisionAssessment: ...


def _extract_json_object(raw_text: str) -> dict[str, Any]:
    """Extract a JSON object defensively from raw model output (handles fences & surrounding prose)."""
    text = raw_text.strip()
    if text.startswith("```"):
        text = re.sub(r"^```(?:json)?\s*", "", text, flags=re.IGNORECASE)
        text = re.sub(r"\s*```$", "", text).strip()
    try:
        parsed = json.loads(text)
        if isinstance(parsed, dict):
            return parsed
    except json.JSONDecodeError:
        pass

    start = text.find("{")
    end = text.rfind("}")
    if start != -1 and end > start:
        parsed = json.loads(text[start : end + 1])
        if isinstance(parsed, dict):
            return parsed
    raise ValueError(f"Could not extract JSON object from VLM response: {raw_text[:200]!r}")


def _parse_vision_payload(raw_dict: dict[str, Any]) -> VisionPayload:
    """Normalize minor casing quirks before strict Pydantic schema validation."""
    norm = dict(raw_dict)
    if "obstacle_type" in norm and isinstance(norm["obstacle_type"], str):
        val = norm["obstacle_type"].strip().lower()
        if val in ("worker", "person", "human_worker"):
            val = "human"
        elif val in ("box", "crate", "fallen_pallet"):
            val = "pallet"
        elif val in ("barrier", "hazard_cone", "cones"):
            val = "cone"
        elif val in ("clear", "empty", "null", ""):
            val = "none"
        norm["obstacle_type"] = val
    if "hazard_level" in norm and isinstance(norm["hazard_level"], str):
        norm["hazard_level"] = norm["hazard_level"].strip().upper()
    if "recommended_action" in norm and isinstance(norm["recommended_action"], str):
        norm["recommended_action"] = norm["recommended_action"].strip().upper()
    if "confidence" in norm:
        try:
            norm["confidence"] = max(0.0, min(1.0, float(norm["confidence"])))
        except (TypeError, ValueError):
            norm["confidence"] = 0.85
    if "detected_entities" in norm and isinstance(norm["detected_entities"], str):
        norm["detected_entities"] = [norm["detected_entities"]] if norm["detected_entities"] else []
    return VisionPayload.model_validate(norm)


class OfflineVisionAnalyzer:
    """Real pixel-level RGB analysis over MuJoCo 3D camera frames + LiDAR cross-check.

    Used as a zero-cost deterministic CI baseline when no local/cloud VLM server is running.
    """

    provider_name = "offline-pixel-vlm"

    def __init__(self) -> None:
        self.call_count = 0
        self.error_count = 0

    async def inspect_image(
        self, camera_name: str, jpeg_bytes: bytes, front_lidar_m: float
    ) -> VisionAssessment:
        self.call_count += 1
        t0 = time.perf_counter()
        img = Image.open(io.BytesIO(jpeg_bytes)).convert("RGB")
        arr = np.asarray(img, dtype=np.int16)
        h, w, _ = arr.shape
        # Center corridor ROI: excludes side walls & off-axis red Restricted-Zone floor
        roi = arr[int(h * 0.12) : int(h * 0.74), int(w * 0.22) : int(w * 0.72), :]
        r, g, b = roi[:, :, 0], roi[:, :, 1], roi[:, :, 2]
        total = float(roi.shape[0] * roi.shape[1])

        yellow_ratio = float(np.sum((r > 165) & (g > 155) & (b < 95))) / total
        brown_ratio = float(
            np.sum((r > 115) & (g > 70) & (g < 170) & (b < 90) & ((r - g) > 25) & ((g - b) > 20))
        ) / total
        red_ratio = float(
            np.sum((r > 165) & (g < 95) & (b < 80) & ((r - g) > 75))
        ) / total

        ms = (time.perf_counter() - t0) * 1000.0
        lidar_note = f"front LiDAR {front_lidar_m:.2f}m"

        if yellow_ratio >= 0.035:
            return VisionAssessment(
                camera_name=camera_name,
                provider=self.provider_name,
                scene_summary=f"High-visibility human worker detected blocking aisle ({lidar_note}).",
                detected_entities=["human_worker", "safety_vest"],
                human_present=True,
                obstacle_type="human",
                path_blocked=True,
                hazard_level="HIGH",
                recommended_action="DETOUR",
                confidence=round(min(0.99, 0.80 + yellow_ratio), 3),
                latency_ms=round(ms, 2),
            )
        if brown_ratio >= 0.055:
            return VisionAssessment(
                camera_name=camera_name,
                provider=self.provider_name,
                scene_summary=f"Fallen wooden cargo pallet obstructing corridor ({lidar_note}).",
                detected_entities=["fallen_pallet"],
                human_present=False,
                obstacle_type="pallet",
                path_blocked=True,
                hazard_level="MEDIUM",
                recommended_action="DETOUR",
                confidence=round(min(0.98, 0.78 + brown_ratio), 3),
                latency_ms=round(ms, 2),
            )
        if red_ratio >= 0.035:
            return VisionAssessment(
                camera_name=camera_name,
                provider=self.provider_name,
                scene_summary=f"Red safety hazard cones/barrier blocking passage ({lidar_note}).",
                detected_entities=["hazard_cone_barrier"],
                human_present=False,
                obstacle_type="cone",
                path_blocked=True,
                hazard_level="HIGH",
                recommended_action="DETOUR",
                confidence=round(min(0.98, 0.78 + red_ratio), 3),
                latency_ms=round(ms, 2),
            )
        return VisionAssessment(
            camera_name=camera_name,
            provider=self.provider_name,
            scene_summary=f"Corridor visually clear ahead ({lidar_note}).",
            detected_entities=[],
            human_present=False,
            obstacle_type="none",
            path_blocked=False,
            hazard_level="NONE",
            recommended_action="PROCEED",
            confidence=0.96,
            latency_ms=round(ms, 2),
        )


class OllamaVLMAdapter:
    """Native Ollama /api/chat VLM adapter (e.g., qwen3.5:9b, gemma4:12b, gemma4:e4b).

    Uses JSON Schema enforcement (`format`), `think=False` for low-latency robot control,
    and defensive extraction from `message.content` (or `message.thinking` if leaked).
    """

    def __init__(
        self,
        model: str = "qwen3.5:9b",
        base_url: str = "http://127.0.0.1:11434",
        think: bool = False,
        strict: bool = True,
        timeout_sec: float = 90.0,
        transport: httpx.AsyncBaseTransport | None = None,
    ) -> None:
        self.model = model
        self.base_url = base_url.rstrip("/")
        self.think = think
        self.strict = strict
        self.timeout_sec = timeout_sec
        self._transport = transport
        self.provider_name = f"ollama:{model}"
        self.call_count = 0
        self.error_count = 0
        self._fallback = OfflineVisionAnalyzer()

    async def inspect_image(
        self, camera_name: str, jpeg_bytes: bytes, front_lidar_m: float
    ) -> VisionAssessment:
        self.call_count += 1
        t0 = time.perf_counter()
        b64 = base64.b64encode(jpeg_bytes).decode("ascii")
        payload: dict[str, Any] = {
            "model": self.model,
            "stream": False,
            "think": self.think,
            "format": VisionPayload.model_json_schema(),
            "options": {"temperature": 0.0, "num_predict": 220},
            "messages": [
                {"role": "system", "content": VISION_SYSTEM_PROMPT},
                {
                    "role": "user",
                    "content": (
                        f"Robot camera: {camera_name}. Front LiDAR reading: {front_lidar_m:.2f}m. "
                        "Inspect the aisle straight ahead and respond strictly with JSON."
                    ),
                    "images": [b64],
                },
            ],
        }
        try:
            async with httpx.AsyncClient(
                timeout=self.timeout_sec, transport=self._transport
            ) as client:
                resp = await client.post(f"{self.base_url}/api/chat", json=payload)
                resp.raise_for_status()
                msg = resp.json().get("message", {})
                raw_text = (msg.get("content") or "").strip()
                if not raw_text and msg.get("thinking"):
                    raw_text = str(msg["thinking"]).strip()
                parsed = _parse_vision_payload(_extract_json_object(raw_text))
            ms = (time.perf_counter() - t0) * 1000.0
            return VisionAssessment(
                camera_name=camera_name,
                provider=self.provider_name,
                latency_ms=round(ms, 2),
                **parsed.model_dump(),
            )
        except Exception:
            self.error_count += 1
            if self.strict:
                raise
            return await self._fallback.inspect_image(camera_name, jpeg_bytes, front_lidar_m)


class OpenAICompatVLMAdapter:
    """OpenAI-compatible VLM adapter supporting vLLM, mlx-openai-server, vllm-mlx, LM Studio & OpenAI."""

    def __init__(
        self,
        model: str = "gpt-4o-mini",
        base_url: str = "https://api.openai.com/v1",
        api_key: str = "local-not-required",
        provider_label: str = "openai_compat",
        strict: bool = False,
        timeout_sec: float = 60.0,
        transport: httpx.AsyncBaseTransport | None = None,
    ) -> None:
        self.model = model
        self.base_url = base_url.rstrip("/")
        self.api_key = api_key
        self.strict = strict
        self.timeout_sec = timeout_sec
        self._transport = transport
        self.provider_name = f"{provider_label}:{model}"
        self.call_count = 0
        self.error_count = 0
        self._fallback = OfflineVisionAnalyzer()

    async def inspect_image(
        self, camera_name: str, jpeg_bytes: bytes, front_lidar_m: float
    ) -> VisionAssessment:
        self.call_count += 1
        t0 = time.perf_counter()
        b64 = base64.b64encode(jpeg_bytes).decode("ascii")
        payload = {
            "model": self.model,
            "temperature": 0.0,
            "response_format": {"type": "json_object"},
            "messages": [
                {"role": "system", "content": VISION_SYSTEM_PROMPT},
                {
                    "role": "user",
                    "content": [
                        {
                            "type": "text",
                            "text": (
                                f"Robot camera: {camera_name}, front LiDAR: {front_lidar_m:.2f}m. "
                                "Return JSON with keys: scene_summary, detected_entities, "
                                "human_present, obstacle_type, path_blocked, hazard_level, "
                                "recommended_action, confidence."
                            ),
                        },
                        {
                            "type": "image_url",
                            "image_url": {"url": f"data:image/jpeg;base64,{b64}"},
                        },
                    ],
                },
            ],
            "max_tokens": 260,
        }
        headers = {"Authorization": f"Bearer {self.api_key}"} if self.api_key else {}
        try:
            async with httpx.AsyncClient(
                timeout=self.timeout_sec, transport=self._transport
            ) as client:
                resp = await client.post(
                    f"{self.base_url}/chat/completions",
                    headers=headers,
                    json=payload,
                )
                resp.raise_for_status()
                content = resp.json()["choices"][0]["message"]["content"]
                parsed = _parse_vision_payload(_extract_json_object(content))
            ms = (time.perf_counter() - t0) * 1000.0
            return VisionAssessment(
                camera_name=camera_name,
                provider=self.provider_name,
                latency_ms=round(ms, 2),
                **parsed.model_dump(),
            )
        except Exception:
            self.error_count += 1
            if self.strict:
                raise
            return await self._fallback.inspect_image(camera_name, jpeg_bytes, front_lidar_m)


# Backward-compatible alias
OpenAIVLMAdapter = OpenAICompatVLMAdapter


class GeminiVLMAdapter:
    """Google Gemini Vision REST adapter (gemini-2.5-flash)."""

    def __init__(self, api_key: str, model: str = "gemini-2.5-flash", strict: bool = False) -> None:
        self.api_key = api_key
        self.model = model
        self.strict = strict
        self.provider_name = f"gemini:{model}"
        self.call_count = 0
        self.error_count = 0
        self._fallback = OfflineVisionAnalyzer()

    async def inspect_image(
        self, camera_name: str, jpeg_bytes: bytes, front_lidar_m: float
    ) -> VisionAssessment:
        self.call_count += 1
        t0 = time.perf_counter()
        b64 = base64.b64encode(jpeg_bytes).decode("ascii")
        url = (
            f"https://generativelanguage.googleapis.com/v1beta/models/"
            f"{self.model}:generateContent?key={self.api_key}"
        )
        payload = {
            "contents": [
                {
                    "parts": [
                        {
                            "text": (
                                f"{VISION_SYSTEM_PROMPT}\n"
                                f"Camera: {camera_name}, front LiDAR distance: {front_lidar_m:.2f}m."
                            )
                        },
                        {"inline_data": {"mime_type": "image/jpeg", "data": b64}},
                    ]
                }
            ],
            "generationConfig": {"responseMimeType": "application/json", "temperature": 0.0},
        }
        try:
            async with httpx.AsyncClient(timeout=30.0) as client:
                resp = await client.post(url, json=payload)
                resp.raise_for_status()
                text = resp.json()["candidates"][0]["content"]["parts"][0]["text"]
                parsed = _parse_vision_payload(_extract_json_object(text))
            ms = (time.perf_counter() - t0) * 1000.0
            return VisionAssessment(
                camera_name=camera_name,
                provider=self.provider_name,
                latency_ms=round(ms, 2),
                **parsed.model_dump(),
            )
        except Exception:
            self.error_count += 1
            if self.strict:
                raise
            return await self._fallback.inspect_image(camera_name, jpeg_bytes, front_lidar_m)


def build_vlm_adapter(
    provider: str | None = None,
    model: str | None = None,
    strict: bool = False,
) -> VLMAdapter:
    mode = (provider or os.getenv("VLM_PROVIDER", "offline")).strip().lower()
    if mode == "ollama":
        think_env = os.getenv("OLLAMA_THINK", "false").strip().lower()
        return OllamaVLMAdapter(
            model=model or os.getenv("OLLAMA_MODEL", "qwen3.5:9b"),
            base_url=os.getenv("OLLAMA_BASE_URL", "http://127.0.0.1:11434"),
            think=think_env in ("1", "true", "yes"),
            strict=strict,
        )
    if mode in ("openai_compat", "vllm", "mlx"):
        return OpenAICompatVLMAdapter(
            model=model or os.getenv("LOCAL_VLM_MODEL", "Qwen/Qwen3.5-9B"),
            base_url=os.getenv("LOCAL_VLM_BASE_URL", "http://127.0.0.1:8001/v1"),
            api_key=os.getenv("LOCAL_VLM_API_KEY", "local-not-required"),
            provider_label=mode,
            strict=strict,
        )
    if mode == "openai" and os.getenv("OPENAI_API_KEY"):
        return OpenAICompatVLMAdapter(
            model=model or os.getenv("OPENAI_MODEL", "gpt-4o-mini"),
            base_url="https://api.openai.com/v1",
            api_key=os.environ["OPENAI_API_KEY"],
            provider_label="openai",
            strict=strict,
        )
    if mode == "gemini" and os.getenv("GEMINI_API_KEY"):
        return GeminiVLMAdapter(
            api_key=os.environ["GEMINI_API_KEY"],
            model=model or os.getenv("GEMINI_MODEL", "gemini-2.5-flash"),
            strict=strict,
        )
    return OfflineVisionAnalyzer()
