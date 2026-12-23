import React, { useEffect, useMemo, useState } from "react";
import { CameraFeedPanel } from "./components/CameraFeedPanel";
import { MissionTracePanel } from "./components/MissionTracePanel";
import { WarehouseMapCanvas } from "./components/WarehouseMapCanvas";
import type { AgentTraceEvent, FleetState, MissionResult } from "./types";
import "./styles.css";

const API_BASE = import.meta.env.VITE_API_BASE || "http://127.0.0.1:8000";

export const App: React.FC = () => {
  const [fleet, setFleet] = useState<FleetState | null>(null);
  const [selectedRobot, setSelectedRobot] = useState<string>("patrol_01");
  const [tick, setTick] = useState<number>(0);
  const [traces, setTraces] = useState<AgentTraceEvent[]>([]);
  const [result, setResult] = useState<MissionResult | null>(null);
  const [running, setRunning] = useState<boolean>(false);

  const fetchState = async () => {
    try {
      const resp = await fetch(`${API_BASE}/api/fleet/state`);
      if (resp.ok) {
        setFleet(await resp.json());
      }
    } catch {
      // Backend starting up
    }
  };

  useEffect(() => {
    fetchState();
    const stateTimer = setInterval(fetchState, 350);
    const camTimer = setInterval(() => setTick((t) => t + 1), 650);
    return () => {
      clearInterval(stateTimer);
      clearInterval(camTimer);
    };
  }, []);

  const lastVisionVerdict = useMemo(() => {
    const rev = [...traces].reverse().find((t) => t.kind === "vision");
    return rev ? { title: rev.title, detail: rev.detail, status: rev.status } : null;
  }, [traces]);

  const handleRunMission = async (instruction: string) => {
    setRunning(true);
    setTraces([]);
    setResult(null);
    try {
      const resp = await fetch(`${API_BASE}/api/missions/stream`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ instruction }),
      });
      const reader = resp.body?.getReader();
      if (!reader) return;
      const decoder = new TextDecoder();
      let buffer = "";
      while (true) {
        const { done, value } = await reader.read();
        if (done) break;
        buffer += decoder.decode(value, { stream: true });
        const parts = buffer.split("\n\n");
        buffer = parts.pop() || "";
        for (const chunk of parts) {
          const line = chunk.trim();
          if (!line.startsWith("data:")) continue;
          const msg = JSON.parse(line.slice(5).trim());
          if (msg.type === "trace") {
            setTraces((prev) => [...prev, msg.payload]);
          } else if (msg.type === "result") {
            setResult(msg.payload);
          }
        }
      }
    } finally {
      setRunning(false);
      await fetchState();
      setTick((t) => t + 1);
    }
  };

  const handleToggleEstop = async () => {
    await fetch(`${API_BASE}/api/estop`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ active: !(fleet?.estop_active ?? false) }),
    });
    await fetchState();
  };

  const handleSpawnObstacle = async (
    zone: "Aisle-A" | "Aisle-B",
    obstacle_type: "none" | "human" | "pallet" | "cone"
  ) => {
    await fetch(`${API_BASE}/api/scenarios/obstacle`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ zone, obstacle_type }),
    });
    await fetchState();
    setTick((t) => t + 1);
  };

  const handleLowBattery = async () => {
    await fetch(`${API_BASE}/api/scenarios/battery`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ robot_id: "amr_01", battery_pct: 15.0 }),
    });
    await fetchState();
  };

  const handleReset = async () => {
    await fetch(`${API_BASE}/api/scenarios/reset`, { method: "POST" });
    setTraces([]);
    setResult(null);
    await fetchState();
    setTick((t) => t + 1);
  };

  return (
    <div className="app-shell">
      <header className="topbar">
        <div>
          <h1>ROS 2 VLM Fleet Guard</h1>
          <span className="tagline">
            Heterogeneous Fleet Control · MuJoCo 3D · Protobuf gRPC · Fail-Closed SafetyGuard
          </span>
        </div>
        <div className="fleet-chips">
          {fleet?.robots.map((r) => (
            <button
              key={r.robot_id}
              className={`robot-chip ${selectedRobot === r.robot_id ? "selected" : ""}`}
              onClick={() => setSelectedRobot(r.robot_id)}
            >
              <span className={`dot ${r.robot_id === "amr_01" ? "amr" : "patrol"}`} />
              <b>{r.robot_id}</b>
              <span>{r.active_zone}</span>
              <span>{r.battery_pct.toFixed(0)}%</span>
              <span className="st">{r.status}</span>
            </button>
          ))}
        </div>
      </header>

      <main className="main-grid">
        <div className="left-col">
          <WarehouseMapCanvas
            fleet={fleet}
            selectedRobot={selectedRobot}
            onSelectRobot={setSelectedRobot}
          />
          <CameraFeedPanel
            apiBase={API_BASE}
            selectedRobot={selectedRobot}
            tick={tick}
            lastVisionVerdict={lastVisionVerdict}
          />
        </div>
        <MissionTracePanel
          fleet={fleet}
          traces={traces}
          result={result}
          running={running}
          onRunMission={handleRunMission}
          onToggleEstop={handleToggleEstop}
          onSpawnObstacle={handleSpawnObstacle}
          onLowBattery={handleLowBattery}
          onReset={handleReset}
        />
      </main>
    </div>
  );
};
