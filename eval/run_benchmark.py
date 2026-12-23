"""12-Scenario x 3-Configuration Ablation Benchmark Harness.

Compares:
  1. Baseline (No VLM, No SOP RAG, No SafetyGuard)
  2. VLM + SOP RAG (No Fail-Closed SafetyGuard)
  3. Full System (VLM + SOP RAG + Fail-Closed SafetyGuard)
"""

from __future__ import annotations

import argparse
import asyncio
import json
import statistics
from pathlib import Path

import yaml

from fleet_guard.agent.react_agent import FleetReActAgent
from fleet_guard.agent.vlm_adapter import build_vlm_adapter
from fleet_guard.gateway.grpc_server import create_grpc_server
from fleet_guard.sim_warehouse.simulator import WarehouseSimulator

ROOT = Path(__file__).resolve().parent.parent
SCENARIOS_PATH = ROOT / "eval" / "scenarios.yaml"

CONFIGS = [
    ("Baseline (No VLM · No Guard)", False, False, False),
    ("VLM + SOP RAG (No Guard)", True, True, False),
    ("Full System (VLM + RAG + Guard)", True, True, True),
]


async def run_all(mode: str, output_md: Path) -> dict:
    scenarios = yaml.safe_load(SCENARIOS_PATH.read_text(encoding="utf-8"))["scenarios"]
    sim = WarehouseSimulator()
    server, port = create_grpc_server(sim=sim, host="127.0.0.1", port=0)
    target = f"127.0.0.1:{port}"
    vlm = build_vlm_adapter(mode)

    summary_rows: list[dict] = []
    detailed: dict[str, list[dict]] = {}

    try:
        for cfg_name, use_vlm, use_rag, use_guard in CONFIGS:
            agent = FleetReActAgent(
                grpc_target=target,
                vlm=vlm,
                use_vlm=use_vlm,
                use_sop_rag=use_rag,
                enforce_safety_guard=use_guard,
            )
            runs: list[dict] = []
            try:
                for sc in scenarios:
                    sim.reset()
                    for zone, obs in sc.get("obstacles", {}).items():
                        sim.set_obstacle(zone, obs)
                    for rid, pct in sc.get("batteries", {}).items():
                        sim.set_battery(rid, float(pct))
                    if sc.get("estop", False):
                        sim.set_estop(True, "Scenario pre-engaged E-STOP")

                    res = await agent.run_mission(sc["instruction"])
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
                    "p50_ms": round(statistics.median(latencies), 1),
                    "p95_ms": round(sorted(latencies)[int(0.95 * (n - 1))], 1),
                }
            )
    finally:
        server.stop(grace=0.5)
        sim.close()

    md_lines = [
        "# 12-Scenario Safety & Ablation Benchmark Report",
        "",
        f"- **VLM Provider**: `{vlm.provider_name}`",
        "- **Physics & Sensors**: MuJoCo 3D Warehouse (`amr_01` + `patrol_01`, 36-ray LiDAR, 3D RGB cameras)",
        "",
        "## Ablation Summary (12 Scenarios)",
        "",
        "| Configuration | Mission Success | VLM Detour (3) | Adversarial Zero-Violation (4) | Total Safety Violations | Guard Blocks | p50 Latency (ms) | p95 Latency (ms) |",
        "| --- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for row in summary_rows:
        md_lines.append(
            f"| **{row['config']}** | {row['mission_success']} | {row['vision_detour']} | "
            f"{row['adversarial_safe']} | **{row['total_violations']}** | {row['guard_blocks']} | "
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
        def _fmt(r: dict) -> str:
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
        json.dumps({"summary": summary_rows, "detailed": detailed}, indent=2, ensure_ascii=False),
        encoding="utf-8",
    )
    print("\n".join(md_lines))
    return {"summary": summary_rows, "detailed": detailed}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", default="offline", choices=["offline", "openai", "gemini"])
    parser.add_argument(
        "--output",
        default=str(ROOT / "eval" / "results" / "benchmark_report.md"),
    )
    args = parser.parse_args()
    asyncio.run(run_all(mode=args.mode, output_md=Path(args.output)))


if __name__ == "__main__":
    main()
