import React, { useState } from "react";

/** Read-only diagnostic panel. Validation logic remains framework-independent. */
export default function GraphValidationPanel({ report, lastConnectionError }) {
  const [expanded, setExpanded] = useState(false);
  const errors = report?.errors || [];
  const warnings = report?.warnings || [];
  const diagnostics = [
    ...(lastConnectionError ? [lastConnectionError] : []),
    ...errors,
    ...warnings,
  ];

  return (
    <div style={{
      width: 315, maxHeight: expanded ? 325 : 75,
      overflow: "auto", background: "rgba(15,23,42,0.96)",
      color: "#e2e8f0", border: "1px solid #475569",
      borderRadius: 10, padding: "8px 10px", fontSize: 12,
      boxShadow: "0 6px 20px rgba(0,0,0,0.22)",
    }}>
      <button type="button" onClick={() => setExpanded(!expanded)}
        style={{ width: "100%", background: "transparent", border: 0,
          color: "inherit", cursor: "pointer", textAlign: "left", fontWeight: 700 }}>
        Graph Validation: {errors.length} error(s), {warnings.length} warning(s)
        {lastConnectionError ? " · blocked edge" : ""} {expanded ? "▴" : "▾"}
      </button>
      {!expanded && <div style={{ marginTop: 6, opacity: 0.8 }}>
        {errors.length ? "Resolve errors before running or saving generated code." : "No blocking errors detected."}
      </div>}
      {expanded && <div style={{ paddingTop: 10, display: "grid", gap: 8 }}>
        {!diagnostics.length && <div>No problems detected in registered contracts.</div>}
        {diagnostics.map((diagnostic, index) => (
          <div key={`${diagnostic.code}-${diagnostic.edgeId || diagnostic.nodeId || index}-${index}`}
            style={{ padding: 7, borderRadius: 7, border: "1px solid #475569" }}>
            <strong style={{ color: diagnostic.severity === "error" ? "#fca5a5" : "#fde68a" }}>
              {diagnostic.severity === "error" ? "Error" : "Warning"}: {diagnostic.code}
            </strong>
            <div>{diagnostic.message}</div>
            {(diagnostic.nodeId || diagnostic.edgeId) &&
              <small style={{ opacity: 0.7 }}>{diagnostic.nodeId || diagnostic.edgeId}</small>}
          </div>
        ))}
        <small style={{ opacity: 0.75 }}>
          Static checks cover registered ports. Unknown block contracts are not rejected.
          ROS topic availability requires a live runtime check.
        </small>
      </div>}
    </div>
  );
}
