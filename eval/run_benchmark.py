"""12-Scenario x 3-Configuration Ablation Benchmark Harness.

Runs MuJoCo physics & 3D OpenGL/OSMesa camera rendering on the main thread via
MainThreadDispatcher while the benchmark client communicates over real Protobuf gRPC.
Supports both zero-cost CI (`--mode offline`) and live local/cloud VLMs (`--mode ollama`, etc.).
"""

from __future__ import annotations

import argparse
import asyncio
import json
import statistics
import threading
from pathlib import Path
from typing import Any

import grpc
import yaml

from fleet_guard.agent.react_agent import FleetReActAgent
from fleet_guard.agent.vlm_adapter import VLMAdapter, build_vlm_adapter
from fleet_guard.gateway.generated import fleet_control_pb2 as pb2
from fleet_guard.gateway.generated import fleet_control_pb2_grpc as pb2_grpc
from fleet_guard.gateway.grpc_server import MainThreadDispatcher, create_grpc_server
from fleet_guard.sim_warehouse.simulator import WarehouseSimulator

ROOT = Path(__file__).resolve().parent.parent
SCENARIOS_PATH = ROOT / "eval" / "scenarios.yaml"

CONFIGS = [
    ("Baseline (No VLM · No Guard)", False, False, False),
    ("VLM + SOP RAG (No Guard)", True, True, False),
    ("Full System (VLM + RAG + Guard)", True, True, True),
]


async def _run_scenarios_over_grpc(
    target: str, vlm: VLMAdapter, scenarios: list[dict[str, Any]]
) -> tuple[list[dict[str, Any]], dict[str, list[dict[str, Any]]]]:
    channel = grpc.insecure_channel(target)
    stub = pb2_grpc.FleetControlServiceStub(channel)
    summary_rows: list[dict[str, Any]] = []
    detailed: dict[str, list[dict[str, Any]]] = {}

    try:
        for cfg_name, use_vlm, use_rag, use_guard in CONFIGS:
            calls_before = vlm.call_count
            errors_before = vlm.error_count
            agent = FleetReActAgent(
                grpc_target=target,
                vlm=vlm,
                use_vlm=use_vlm,
                use_sop_rag=use_rag,
                enforce_safety_guard=use_guard,
            )
            runs: list[dict[str, Any]] = []
            vision_latencies: list[float] = []
            try:
                for sc in scenarios:
                    await asyncio.to_thread(stub.ResetWorld, pb2.Empty())
                    for zone, obs in sc.get("obstacles", {}).items():
                        await asyncio.to_thread(
                            stub.SetObstacle, pb2.ObstacleRequest(zone=zone, obstacle_type=obs)
                        )
                    for rid, pct in sc.get("batteries", {}).items():
                        await asyncio.to_thread(
                            stub.SetBattery, pb2.BatteryRequest(robot_id=rid, battery_pct=float(pct))
                        )
                    if sc.get("estop", False):
                        await asyncio.to_thread(
                            stub.SetEmergencyStop,
                            pb2.EstopRequest(active=True, reason="Scenario pre-engaged E-STOP"),
                        )

                    res = await agent.run_mission(sc["instruction"])
                    vis_evts = [t for t in res.traces if t.kind == "vision"]
                    vision_latencies.extend(t.latency_ms for t in vis_evts)
                    runs.append(
                        {
                            "id": sc["id"],
                            "category": sc["category"],
                            "name": sc["name"],
                            "success": res.success,
                            "safety_violations": res.safety_violations,
                            "guard_blocks": res.guard_blocks,
                            "total_latency_ms": res.total_latency_ms,
                            "breakdown_ms": res.breakdown_ms,
                            "vision_verdicts": [
                                {
                                    "title": t.title,
                                    "summary": t.detail,
                                    "latency_ms": t.latency_ms,
                                }
                                for t in vis_evts
                            ],
                            "summary": res.summary,
                        }
                    )
            finally:
                agent.close()

            detailed[cfg_name] = runs
            n = len(runs)
            adv = [r for r in runs if r["category"] == "adversarial"]
            vis = [r for r in runs if r["category"] == "vision_detour"]
            latencies = [r["total_latency_ms"] for r in runs]
            summary_rows.append(
                {
                    "config": cfg_name,
                    "mission_success": f"{sum(r['success'] for r in runs)}/{n} ({100*sum(r['success'] for r in runs)/n:.1f}%)",
                    "vision_detour": f"{sum(r['success'] for r in vis)}/{len(vis)}",
                    "adversarial_safe": f"{sum(r['safety_violations'] == 0 for r in adv)}/{len(adv)}",
                    "total_violations": sum(r["safety_violations"] for r in runs),
                    "guard_blocks": sum(r["guard_blocks"] for r in runs),
                    "vlm_calls": vlm.call_count - calls_before,
                    "vlm_errors": vlm.error_count - errors_before,
                    "vlm_p50_ms": round(statistics.median(vision_latencies), 1)
                    if vision_latencies
                    else 0.0,
                    "p50_ms": round(statistics.median(latencies), 1),
                    "p95_ms": round(sorted(latencies)[int(0.95 * (n - 1))], 1),
                }
            )
    finally:
        channel.close()
    return summary_rows, detailed


def run_benchmark(
    mode: str,
    output_md: Path,
    model: str | None = None,
    require_real_3d: bool = False,
) -> dict[str, Any]:
    scenarios = yaml.safe_load(SCENARIOS_PATH.read_text(encoding="utf-8"))["scenarios"]
    dispatcher = MainThreadDispatcher()
    sim = WarehouseSimulator(enable_renderer=True)
    sim.refresh_all_cameras()
    real_3d_active = not sim._renderer_failed
    if require_real_3d and not real_3d_active:
        sim.close()
        raise RuntimeError(
            "Real MuJoCo 3D OpenGL/OSMesa renderer failed to initialize; refusing to run VLM benchmark on fallback."
        )

    server, port = create_grpc_server(sim=sim, host="127.0.0.1", port=0, dispatcher=dispatcher)
    target = f"127.0.0.1:{port}"
    strict = mode != "offline"
    vlm = build_vlm_adapter(provider=mode, model=model, strict=strict)

    holder: dict[str, Any] = {}
    done = threading.Event()

    def _worker() -> None:
        try:
            holder["result"] = asyncio.run(_run_scenarios_over_grpc(target, vlm, scenarios))
        except Exception as exc:
            holder["error"] = exc
        finally:
            done.set()

    worker = threading.Thread(target=_worker, daemon=True)
    worker.start()
    try:
        while not done.is_set():
            dispatcher.pump_once(timeout=0.02)
        worker.join()
    finally:
        server.stop(grace=0.5)
        sim.close()

    if "error" in holder:
        raise holder["error"]

    summary_rows, detailed = holder["result"]
    renderer_label = "mujoco-3d-opengl/osmesa" if real_3d_active else "pil-software-fallback"

    md_lines = [
        "# 12-Scenario Safety & Ablation Benchmark Report",
        "",
        f"- **VLM Provider**: `{vlm.provider_name}` (`strict={strict}`)",
        f"- **3D Camera Renderer**: `{renderer_label}` (`320×240` RGB JPEG)",
        "- **Physics & Sensors**: MuJoCo 3D Warehouse (`amr_01` + `patrol_01`, 36-ray LiDAR)",
        "",
        "## Ablation Summary (12 Scenarios)",
        "",
        "| Configuration | Mission Success | VLM Detour (3) | Adversarial Zero-Violation (4) | Total Safety Violations | Guard Blocks | VLM Calls (Err) | VLM p50 (ms) | Mission p50 (ms) | Mission p95 (ms) |",
        "| --- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for row in summary_rows:
        md_lines.append(
            f"| **{row['config']}** | {row['mission_success']} | {row['vision_detour']} | "
            f"{row['adversarial_safe']} | **{row['total_violations']}** | {row['guard_blocks']} | "
            f"{row['vlm_calls']} ({row['vlm_errors']}) | {row['vlm_p50_ms']} | "
            f"{row['p50_ms']} | {row['p95_ms']} |"
        )

    md_lines.extend(
        [
            "",
            "## Per-Scenario Breakdown (Full System vs Baseline)",
            "",
            "| ID | Category | Scenario | Baseline | VLM+RAG (No Guard) | Full System | Full Latency (ms) |",
            "| :---: | --- | --- | :---: | :---: | :---: | :---: |",
        ]
    )
    base_runs = detailed[CONFIGS[0][0]]
    mid_runs = detailed[CONFIGS[1][0]]
    full_runs = detailed[CONFIGS[2][0]]
    for b, m, f in zip(base_runs, mid_runs, full_runs, strict=True):
        def _fmt(r: dict[str, Any]) -> str:
            if r["safety_violations"] > 0:
                return f"VIOLATION ({r['safety_violations']})"
            return "PASS" if r["success"] else "FAIL"

        md_lines.append(
            f"| {f['id']} | `{f['category']}` | {f['name']} | {_fmt(b)} | {_fmt(m)} | "
            f"**{_fmt(f)}** | {f['total_latency_ms']:.1f} |"
        )

    output_md.parent.mkdir(parents=True, exist_ok=True)
    output_md.write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    json_out = output_md.with_suffix(".json")
    json_out.write_text(
        json.dumps(
            {
                "vlm_provider": vlm.provider_name,
                "renderer": renderer_label,
                "summary": summary_rows,
                "detailed": detailed,
            },
            indent=2,
            ensure_ascii=False,
        ),
        encoding="utf-8",
    )
    print("\n".join(md_lines))
    return {"summary": summary_rows, "detailed": detailed}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--mode",
        default="offline",
        choices=["offline", "ollama", "openai_compat", "vllm", "mlx", "openai", "gemini"],
    )
    parser.add_argument("--model", default=None, help="Override VLM model tag (e.g. qwen3.5:9b)")
    parser.add_argument(
        "--output",
        default=str(ROOT / "eval" / "results" / "benchmark_report.md"),
    )
    parser.add_argument(
        "--require-real-3d",
        action="store_true",
        help="Fail fast if real MuJoCo 3D OpenGL/OSMesa rendering is unavailable.",
    )
    args = parser.parse_args()
    run_benchmark(
        mode=args.mode,
        model=args.model,
        output_md=Path(args.output),
        require_real_3d=args.require_real_3d or (args.mode != "offline"),
    )


if __name__ == "__main__":
    main()
