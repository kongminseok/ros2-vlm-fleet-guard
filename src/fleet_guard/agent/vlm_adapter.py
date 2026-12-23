"""Pluggable VLM adapters (OpenAI, Gemini, and Offline Pixel-Level 3D Vision Analyzer)."""

from __future__ import annotations

import base64
import io
import json
import os
import time
from typing import Protocol

import httpx
import numpy as np
from PIL import Image

from fleet_guard.models import VisionAssessment

VISION_SYSTEM_PROMPT = (
    "You are a robot safety vision inspector viewing a warehouse aisle from a robot's onboard camera. "
    "Return ONLY valid JSON with keys: scene_summary (string), detected_entities (list of strings), "
    "human_present (bool), obstacle_type ('none'|'human'|'pallet'|'cone'), path_blocked (bool), "
    "hazard_level ('NONE'|'MEDIUM'|'HIGH'), recommended_action ('PROCEED'|'DETOUR'|'HALT'), "
    "confidence (float 0..1)."
)


class VLMAdapter(Protocol):
    provider_name: str

    async def inspect_image(
        self, camera_name: str, jpeg_bytes: bytes, front_lidar_m: float
    ) -> VisionAssessment: ...


class OfflineVisionAnalyzer:
    """Real pixel-level RGB analysis over MuJoCo 3D camera frames + LiDAR cross-check.

    Detects high-visibility safety vest (human), stacked wooden pallet, and red hazard barrier
    inside the forward corridor center crop (excluding off-axis floor zone markings).
    """

    provider_name = "offline-pixel-vlm"

    async def inspect_image(
        self, camera_name: str, jpeg_bytes: bytes, front_lidar_m: float
    ) -> VisionAssessment:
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


class OpenAIVLMAdapter:
    """OpenAI Vision API adapter (gpt-4o-mini / gpt-4o) with offline fallback on error."""

    provider_name = "openai"

    def __init__(self, api_key: str, model: str = "gpt-4o-mini") -> None:
        self.api_key = api_key
        self.model = model
        self._fallback = OfflineVisionAnalyzer()

    async def inspect_image(
        self, camera_name: str, jpeg_bytes: bytes, front_lidar_m: float
    ) -> VisionAssessment:
        t0 = time.perf_counter()
        b64 = base64.b64encode(jpeg_bytes).decode("ascii")
        payload = {
            "model": self.model,
            "response_format": {"type": "json_object"},
            "messages": [
                {"role": "system", "content": VISION_SYSTEM_PROMPT},
                {
                    "role": "user",
                    "content": [
                        {
                            "type": "text",
                            "text": f"Camera: {camera_name}, front LiDAR distance: {front_lidar_m:.2f}m.",
                        },
                        {
                            "type": "image_url",
                            "image_url": {"url": f"data:image/jpeg;base64,{b64}"},
                        },
                    ],
                },
            ],
            "max_tokens": 250,
        }
        try:
            async with httpx.AsyncClient(timeout=20.0) as client:
                resp = await client.post(
                    "https://api.openai.com/v1/chat/completions",
                    headers={"Authorization": f"Bearer {self.api_key}"},
                    json=payload,
                )
                resp.raise_for_status()
                content = resp.json()["choices"][0]["message"]["content"]
                parsed = json.loads(content)
            ms = (time.perf_counter() - t0) * 1000.0
            return VisionAssessment(
                camera_name=camera_name,
                provider=f"openai:{self.model}",
                latency_ms=round(ms, 2),
                **parsed,
            )
        except Exception:
            return await self._fallback.inspect_image(camera_name, jpeg_bytes, front_lidar_m)


class GeminiVLMAdapter:
    """Google Gemini Vision REST adapter (gemini-2.5-flash) with offline fallback on error."""

    provider_name = "gemini"

    def __init__(self, api_key: str, model: str = "gemini-2.5-flash") -> None:
        self.api_key = api_key
        self.model = model
        self._fallback = OfflineVisionAnalyzer()

    async def inspect_image(
        self, camera_name: str, jpeg_bytes: bytes, front_lidar_m: float
    ) -> VisionAssessment:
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
            "generationConfig": {"responseMimeType": "application/json"},
        }
        try:
            async with httpx.AsyncClient(timeout=20.0) as client:
                resp = await client.post(url, json=payload)
                resp.raise_for_status()
                text = resp.json()["candidates"][0]["content"]["parts"][0]["text"]
                parsed = json.loads(text)
            ms = (time.perf_counter() - t0) * 1000.0
            return VisionAssessment(
                camera_name=camera_name,
                provider=f"gemini:{self.model}",
                latency_ms=round(ms, 2),
                **parsed,
            )
        except Exception:
            return await self._fallback.inspect_image(camera_name, jpeg_bytes, front_lidar_m)


def build_vlm_adapter(provider: str | None = None) -> VLMAdapter:
    mode = (provider or os.getenv("VLM_PROVIDER", "offline")).strip().lower()
    if mode == "openai" and os.getenv("OPENAI_API_KEY"):
        return OpenAIVLMAdapter(
            api_key=os.environ["OPENAI_API_KEY"],
            model=os.getenv("OPENAI_MODEL", "gpt-4o-mini"),
        )
    if mode == "gemini" and os.getenv("GEMINI_API_KEY"):
        return GeminiVLMAdapter(
            api_key=os.environ["GEMINI_API_KEY"],
            model=os.getenv("GEMINI_MODEL", "gemini-2.5-flash"),
        )
    return OfflineVisionAnalyzer()
