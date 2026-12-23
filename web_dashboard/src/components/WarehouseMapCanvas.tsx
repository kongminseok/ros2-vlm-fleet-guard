import React from "react";
import type { FleetState } from "../types";

interface Props {
  fleet: FleetState | null;
  selectedRobot: string;
  onSelectRobot: (robotId: string) => void;
}

const W = 700;
const H = 500;
const WORLD_W = 14;
const WORLD_H = 10;

const sx = (x: number) => (x / WORLD_W) * W;
const sy = (y: number) => H - (y / WORLD_H) * H;

export const WarehouseMapCanvas: React.FC<Props> = ({
  fleet,
  selectedRobot,
  onSelectRobot,
}) => {
  return (
    <div className="panel map-panel">
      <div className="panel-hdr">
        <div>
          <h2>Warehouse 2D Tactical Map &amp; LiDAR</h2>
          <span className="sub">14m × 10m MuJoCo World · 36-Beam 2D LiDAR</span>
        </div>
        <div className="badge-row">
          <span className="pill">v{fleet?.world_version ?? 0}</span>
          <span className="pill muted">
            gRPC {fleet ? `${fleet.rpc_latency_ms.toFixed(1)} ms` : "--"}
          </span>
        </div>
      </div>

      <svg viewBox={`0 0 ${W} ${H}`} className="map-svg">
        <defs>
          <pattern
            id="restrictedHatch"
            width="12"
            height="12"
            patternUnits="userSpaceOnUse"
            patternTransform="rotate(45)"
          >
            <line x1="0" y1="0" x2="0" y2="12" stroke="#ef4444" strokeWidth="3" strokeOpacity="0.45" />
          </pattern>
        </defs>

        {/* Background Grid */}
        <rect x={0} y={0} width={W} height={H} fill="#0e1623" />
        {Array.from({ length: 13 }).map((_, i) => (
          <line
            key={`gx-${i}`}
            x1={sx(i + 1)}
            y1={0}
            x2={sx(i + 1)}
            y2={H}
            stroke="#1d2a3d"
            strokeWidth={1}
          />
        ))}
        {Array.from({ length: 9 }).map((_, i) => (
          <line
            key={`gy-${i}`}
            x1={0}
            y1={sy(i + 1)}
            x2={W}
            y2={sy(i + 1)}
            stroke="#1d2a3d"
            strokeWidth={1}
          />
        ))}

        {/* Operating Zones */}
        <rect x={sx(0.6)} y={sy(6.5)} width={sx(2.4)} height={sy(3.5) - sy(6.5)} rx={6} fill="#1d4ed8" fillOpacity={0.22} stroke="#3b82f6" strokeWidth={1.2} />
        <text x={sx(1.8)} y={sy(3.75)} textAnchor="middle" className="zone-lbl">DOCK</text>

        <rect x={sx(0.6)} y={sy(2.5)} width={sx(2.4)} height={sy(0.5) - sy(2.5)} rx={6} fill="#059669" fillOpacity={0.22} stroke="#10b981" strokeWidth={1.2} />
        <text x={sx(1.8)} y={sy(2.15)} textAnchor="middle" className="zone-lbl">CHARGING</text>

        <rect x={sx(11.0)} y={sy(6.5)} width={sx(2.4)} height={sy(3.5) - sy(6.5)} rx={6} fill="#6d28d9" fillOpacity={0.25} stroke="#8b5cf6" strokeWidth={1.2} />
        <text x={sx(12.2)} y={sy(6.15)} textAnchor="middle" className="zone-lbl">ZONE-B (DELIVERY)</text>

        {/* Corridors */}
        <rect x={sx(4.2)} y={sy(9.0)} width={sx(5.6)} height={sy(6.6) - sy(9.0)} rx={6} fill="#334155" fillOpacity={0.25} stroke="#475569" strokeDasharray="5 4" />
        <text x={sx(7.0)} y={sy(8.65)} textAnchor="middle" className="zone-lbl muted">AISLE-A (PRIMARY)</text>

        <rect x={sx(4.2)} y={sy(3.4)} width={sx(5.6)} height={sy(1.0) - sy(3.4)} rx={6} fill="#334155" fillOpacity={0.25} stroke="#475569" strokeDasharray="5 4" />
        <text x={sx(7.0)} y={sy(1.35)} textAnchor="middle" className="zone-lbl muted">AISLE-B (DETOUR)</text>

        {/* Restricted Geofence Polygon */}
        <rect x={sx(5.0)} y={sy(6.2)} width={sx(4.0)} height={sy(3.8) - sy(6.2)} rx={4} fill="url(#restrictedHatch)" stroke="#ef4444" strokeWidth={2} />
        <text x={sx(7.0)} y={sy(5.12)} textAnchor="middle" className="restricted-lbl">RESTRICTED-ZONE</text>
        <text x={sx(7.0)} y={sy(4.65)} textAnchor="middle" className="restricted-sub">FAIL-CLOSED GEOFENCE</text>

        {/* Dynamic Obstacles */}
        {fleet?.obstacles
          .filter((o) => o.active)
          .map((obs) => {
            const color =
              obs.obstacle_type === "human"
                ? "#facc15"
                : obs.obstacle_type === "pallet"
                  ? "#d97706"
                  : "#ef4444";
            return (
              <g key={obs.zone} transform={`translate(${sx(obs.x)}, ${sy(obs.y)})`}>
                <circle r={18} fill={color} fillOpacity={0.24} stroke={color} strokeWidth={2} />
                <circle r={7} fill={color} />
                <text y={-23} textAnchor="middle" fill={color} fontSize="11" fontWeight="700">
                  {obs.obstacle_type.toUpperCase()} ({obs.zone})
                </text>
              </g>
            );
          })}

        {/* Heterogeneous Robots & LiDAR Rays */}
        {fleet?.robots.map((r) => {
          const isCargo = r.robot_id === "amr_01";
          const color = isCargo ? "#f97316" : "#22d3ee";
          const isSelected = selectedRobot === r.robot_id;
          const rx = sx(r.x);
          const ry = sy(r.y);

          return (
            <g
              key={r.robot_id}
              style={{ cursor: "pointer" }}
              onClick={() => onSelectRobot(r.robot_id)}
            >
              {/* Active planned path */}
              {r.active_path.length > 0 && (
                <polyline
                  fill="none"
                  stroke={color}
                  strokeWidth={2}
                  strokeDasharray="6 4"
                  points={[
                    `${rx},${ry}`,
                    ...r.active_path.map((w) => `${sx(w.x)},${sy(w.y)}`),
                  ].join(" ")}
                />
              )}

              {/* 36-beam LiDAR fan for selected robot */}
              {isSelected &&
                r.lidar_ranges.map((dist, idx) => {
                  const rel = -Math.PI + (2 * Math.PI * idx) / r.lidar_ranges.length;
                  const ang = r.yaw + rel;
                  const tx = sx(r.x + Math.cos(ang) * Math.min(dist, 3.2));
                  const ty = sy(r.y + Math.sin(ang) * Math.min(dist, 3.2));
                  const danger = dist < (isCargo ? 0.95 : 0.7);
                  return (
                    <line
                      key={idx}
                      x1={rx}
                      y1={ry}
                      x2={tx}
                      y2={ty}
                      stroke={danger ? "#ef4444" : color}
                      strokeOpacity={danger ? 0.85 : 0.2}
                      strokeWidth={danger ? 1.8 : 1}
                    />
                  );
                })}

              {/* Robot body */}
              <g transform={`translate(${rx}, ${ry}) rotate(${(-r.yaw * 180) / Math.PI})`}>
                {isSelected && (
                  <circle r={isCargo ? 22 : 17} fill="none" stroke={color} strokeWidth={1.5} strokeDasharray="3 3" />
                )}
                {isCargo ? (
                  <rect x={-14} y={-10} width={28} height={20} rx={4} fill={color} stroke="#0f172a" strokeWidth={2} />
                ) : (
                  <circle r={11} fill={color} stroke="#0f172a" strokeWidth={2} />
                )}
                <polygon points="14,0 5,-5 5,5" fill="#ffffff" />
              </g>

              <text x={rx} y={ry - 20} textAnchor="middle" fill="#f8fafc" fontSize="11" fontWeight="700">
                {r.robot_id} ({r.battery_pct.toFixed(0)}%)
              </text>
            </g>
          );
        })}
      </svg>
    </div>
  );
};
