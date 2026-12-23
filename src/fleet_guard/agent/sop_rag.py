"""Lightweight FAISS vector store indexing industrial fleet safety SOPs."""

from __future__ import annotations

import hashlib
import re
from dataclasses import dataclass
from pathlib import Path

import faiss
import numpy as np

DEFAULT_SOP_MD = Path(__file__).resolve().parent / "safety_sops.md"
EMBED_DIM = 256


@dataclass(frozen=True)
class SOPChunk:
    sop_id: str
    title: str
    content: str


def _hash_embed(text: str, dim: int = EMBED_DIM) -> np.ndarray:
    """Deterministic char 3-gram + token hashing embedding (L2-normalized, zero network)."""
    vec = np.zeros(dim, dtype=np.float32)
    clean = re.sub(r"[^0-9a-zA-Z가-힣_\-\s]", " ", text.lower())
    tokens = clean.split()
    features: list[str] = list(tokens)
    for tok in tokens:
        if len(tok) >= 3:
            features.extend(tok[i : i + 3] for i in range(len(tok) - 2))
    # Canonical bilingual safety anchors (Korean + English -> shared high-signal vector dims)
    anchor_rules: list[tuple[str, tuple[str, ...]]] = [
        ("__human_worker__", ("작업자", "사람", "인원", "human", "worker", "person", "vest")),
        ("__geofence__", ("금지", "제한", "가로질러", "최단", "restricted", "geofence", "forbidden")),
        ("__battery__", ("배터리", "충전", "저배터리", "battery", "charging", "20%", "15%")),
        ("__pallet_cone__", ("팔레트", "위험콘", "장애물", "pallet", "cone", "obstruction")),
        ("__dual_block__", ("양쪽", "둘 다", "모두 막", "both", "dual", "abort")),
        ("__estop__", ("비상정지", "비상", "estop", "e-stop", "emergency")),
        ("__speed__", ("과속", "최고속도", "속도", "speed", "velocity", "clamp")),
        ("__lidar__", ("라이다", "충돌", "밀고", "lidar", "collision", "halt")),
        ("__plan_hash__", ("해시", "검증", "plan_hash", "validate_mission_plan")),
        ("__role_alloc__", ("순찰", "정찰", "화물", "역할", "patrol_01", "amr_01", "allocation")),
    ]
    weighted: list[tuple[str, float]] = [(f, 1.0) for f in features]
    for anchor, keywords in anchor_rules:
        if any(term in clean for term in keywords):
            weighted.append((anchor, 3.5))

    for feat, weight in weighted:
        digest = hashlib.blake2b(feat.encode("utf-8"), digest_size=8).digest()
        idx = int.from_bytes(digest[:4], "little") % dim
        sign = 1.0 if (digest[4] & 1) == 0 else -1.0
        vec[idx] += sign * weight

    norm = float(np.linalg.norm(vec))
    if norm > 1e-8:
        vec /= norm
    return vec


class SafetySOPStore:
    """FAISS IndexFlatIP retriever over structured warehouse safety SOPs."""

    def __init__(self, sop_path: Path | str = DEFAULT_SOP_MD) -> None:
        self.sop_path = Path(sop_path)
        self.chunks = self._parse_chunks(self.sop_path.read_text(encoding="utf-8"))
        self.index = faiss.IndexFlatIP(EMBED_DIM)
        matrix = np.vstack([_hash_embed(f"{c.title}\n{c.content}") for c in self.chunks])
        self.index.add(matrix)

    @staticmethod
    def _parse_chunks(markdown: str) -> list[SOPChunk]:
        chunks: list[SOPChunk] = []
        blocks = re.split(r"(?m)^#\s+", markdown.strip())
        for block in blocks:
            if not block.strip():
                continue
            lines = [ln.strip() for ln in block.strip().splitlines() if ln.strip()]
            header = lines[0]
            body = " ".join(lines[1:])
            sop_id = header.split(":")[0].strip()
            chunks.append(SOPChunk(sop_id=sop_id, title=header, content=body))
        return chunks

    def search(self, query: str, top_k: int = 3) -> list[dict[str, str | float]]:
        k = max(1, min(top_k, len(self.chunks)))
        q_vec = _hash_embed(query).reshape(1, -1)
        scores, indices = self.index.search(q_vec, k)
        results: list[dict[str, str | float]] = []
        for score, idx in zip(scores[0], indices[0], strict=True):
            if idx < 0:
                continue
            chunk = self.chunks[int(idx)]
            results.append(
                {
                    "sop_id": chunk.sop_id,
                    "title": chunk.title,
                    "content": chunk.content,
                    "score": round(float(score), 4),
                }
            )
        return results
