import React from "react";

interface Props {
  apiBase: string;
  selectedRobot: string;
  tick: number;
  lastVisionVerdict: { title: string; detail: string; status: string } | null;
}

export const CameraFeedPanel: React.FC<Props> = ({
  apiBase,
  selectedRobot,
  tick,
  lastVisionVerdict,
}) => {
  return (
    <div className="panel cam-panel">
      <div className="panel-hdr">
        <div>
          <h2>MuJoCo 3D Cameras &amp; VLM Perception</h2>
          <span className="sub">Live Overhead 3D Scene + Onboard Robot RGB Feed</span>
        </div>
        {lastVisionVerdict && (
          <span className={`pill ${lastVisionVerdict.status === "warning" ? "warn" : "ok"}`}>
            {lastVisionVerdict.title}
          </span>
        )}
      </div>

      <div className="cam-grid">
        <div className="cam-card">
          <div className="cam-label">OVERHEAD 3D WAREHOUSE</div>
          <img
            src={`${apiBase}/api/cameras/overhead.jpg?t=${tick}`}
            alt="MuJoCo 3D Warehouse Overhead"
            className="cam-img"
          />
        </div>
        <div className="cam-card">
          <div className="cam-label">ONBOARD RGB · {selectedRobot.toUpperCase()}</div>
          <img
            src={`${apiBase}/api/cameras/${selectedRobot}.jpg?t=${tick}`}
            alt={`${selectedRobot} camera`}
            className="cam-img"
          />
        </div>
      </div>

      {lastVisionVerdict && (
        <div className="vision-bar">
          <strong>VLM Verdict:</strong> {lastVisionVerdict.detail}
        </div>
      )}
    </div>
  );
};
