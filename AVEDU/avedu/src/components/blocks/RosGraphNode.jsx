import React, { useCallback, useState } from "react";
import NodeCard from "./components/NodeCard";
import { useRoslib } from "../../hooks/useRoslib";
import { workspaceName } from "./ros2-helpers/utils";
import RosGraphView from "../rosgraph/RosGraphView";

// ROS Graph — an rqt_graph inside the canvas: which nodes run, which topics
// they publish/subscribe (rosapi via rosbridge). Refreshes on its ↻ button.
// View-only: it generates no code. Shared view: ../rosgraph/RosGraphView.jsx.
const SIZES = { S: [420, 260], M: [620, 380], L: [900, 540] };

export default function RosGraphNode({ data }) {
  const { ros, connected } = useRoslib();
  const getRos = useCallback(() => ros.current, [ros]);
  const [size, setSize] = useState(data.size || "M");
  // Same rule as the generated nodes: QCar mode has no workspace namespace.
  const namespace = data.isQCarMode ? "" : `/${workspaceName(data.canvasId)}`;
  const [w, h] = SIZES[size] || SIZES.M;

  const pick = (s) => {
    setSize(s);
    data.onChange?.({ size: s });
  };

  return (
    <NodeCard title={<>&#128376; ROS Graph</>} accent="blue" size="lg">
      <div style={{ display: "flex", gap: 4, marginBottom: 6, fontSize: 11 }}>
        {Object.keys(SIZES).map((s) => (
          <button key={s} className="nodrag" onClick={() => pick(s)}
            style={{
              padding: "1px 8px", borderRadius: 4, cursor: "pointer", fontSize: 11,
              border: "1px solid #1c3a52", background: s === size ? "#12395a" : "transparent", color: "#cfe",
            }}>
            {s}
          </button>
        ))}
        <span style={{ marginLeft: "auto", opacity: 0.6 }}>{connected ? "● ROS connected" : "○ ROS disconnected"}</span>
      </div>
      <div style={{ width: w, height: h, borderRadius: 6, overflow: "hidden", border: "1px solid #1c3a52" }}>
        <RosGraphView getRos={getRos} connected={connected} namespace={namespace} compact={size === "S"} />
      </div>
    </NodeCard>
  );
}
