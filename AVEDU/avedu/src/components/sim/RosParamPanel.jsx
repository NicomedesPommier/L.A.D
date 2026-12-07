import { useState, useEffect, useCallback, useRef } from "react";
import { listRunningParams, setRosParam } from "../../services/fileApi";
import { useVisiblePolling } from "../../hooks/useVisiblePolling";

const POLL_MS = 15000;
const STEP_DEBOUNCE_MS = 300;

// Step for the −/+ buttons: one digit below the value's leading digit
// (0.5 → 0.01, 3 → 0.1, 150 → 10); ints never step below 1.
function stepFor(param, current) {
  if (param.type === "int") {
    const mag = Math.abs(parseInt(current, 10)) || 0;
    return mag >= 100 ? 10 ** (Math.floor(Math.log10(mag)) - 1) : 1;
  }
  const v = Math.abs(parseFloat(current));
  if (!Number.isFinite(v) || v < 1e-9) return 0.1;
  return 10 ** (Math.floor(Math.log10(v)) - 1);
}

// Round away float noise (0.1 + 0.2) without dropping the value's own digits.
function applyStep(param, current, delta) {
  if (param.type === "int") return String((parseInt(current, 10) || 0) + Math.round(delta));
  const stepDecimals = Math.max(0, -Math.floor(Math.log10(Math.abs(delta))));
  const curDecimals = (String(current).split(".")[1] || "").length;
  const decimals = Math.min(10, Math.max(stepDecimals, curDecimals));
  return String(Number(((parseFloat(current) || 0) + delta).toFixed(decimals)));
}

const isNumeric = (p) => p.type === "int" || p.type === "float";

function ParamRow({ canvasId, nodeName, param, onSetDone }) {
  const [editing, setEditing] = useState(false);
  const [draft, setDraft]     = useState(param.value);
  const [status, setStatus]   = useState(null); // "ok" | "err" | "busy" | null
  const [message, setMessage] = useState("");   // node's reply when a set is refused
  const inputRef  = useRef(null);
  const stepTimer = useRef(null);
  const pendingRef = useRef(false);             // stepped value not sent yet

  // Keep draft in sync when the external value changes (poll refresh), unless
  // the user is mid-edit or a stepped value is still waiting to be sent.
  useEffect(() => {
    if (!editing && !pendingRef.current) setDraft(param.value);
  }, [param.value, editing]);

  useEffect(() => {
    if (editing) inputRef.current?.focus();
  }, [editing]);

  useEffect(() => () => clearTimeout(stepTimer.current), []);

  const send = useCallback(async (value) => {
    pendingRef.current = false;
    if (value === param.value) return;
    setStatus("busy");
    setMessage("");
    let ok = false;
    try {
      const res = await setRosParam(canvasId, nodeName, param.name, value, param.type);
      ok = !!res.success;
      if (!ok) {
        // e.g. "'camera_topic' is only read at startup - restart the node to apply it"
        const out = String(res.output || res.error || "Set failed");
        setMessage(out.replace(/^Setting parameter failed:\s*/, ""));
      }
    } catch (e) {
      setMessage(e?.message || "Request failed");
    }
    setStatus(ok ? "ok" : "err");
    if (ok) {
      onSetDone?.();
      setTimeout(() => setStatus((s) => (s === "ok" ? null : s)), 1500);
    } else {
      setDraft(param.value);  // show what the node really holds
    }
  }, [param.value, param.name, param.type, canvasId, nodeName, onSetDone]);

  const commit = useCallback(() => {
    setEditing(false);
    send(String(draft).trim());
  }, [draft, send]);

  // −/+ buttons: update the shown value at once, send after a short pause so
  // a burst of clicks becomes one `param set`. Shift = 10× step.
  const nudge = (dir, e) => {
    const step = stepFor(param, draft) * (e.shiftKey ? 10 : 1);
    const next = applyStep(param, draft, dir * step);
    setDraft(next);
    setStatus(null);
    setMessage("");
    pendingRef.current = true;
    clearTimeout(stepTimer.current);
    stepTimer.current = setTimeout(() => send(next), STEP_DEBOUNCE_MS);
  };

  const onKey = (e) => {
    if (e.key === "Enter") commit();
    if (e.key === "Escape") { setDraft(param.value); setEditing(false); }
    if (isNumeric(param) && (e.key === "ArrowUp" || e.key === "ArrowDown")) {
      e.preventDefault();
      const step = stepFor(param, draft) * (e.shiftKey ? 10 : 1);
      setDraft(applyStep(param, draft, e.key === "ArrowUp" ? step : -step));
    }
  };

  const valueColor = status === "ok" ? "#00ff88"
                   : status === "err" ? "#f44336"
                   : status === "busy" ? "#ffcd1c"
                   : "#e6f1ff";

  const btn = {
    background: "#0d2035", border: "1px solid #1c3a52", borderRadius: 4,
    color: "#7df9ff", cursor: "pointer", fontSize: "0.75rem", lineHeight: 1,
    width: 20, height: 20, padding: 0, flexShrink: 0,
  };

  let valueEl;
  if (param.type === "bool") {
    const on = String(draft) === "true";
    valueEl = (
      <button
        onClick={() => { const next = on ? "false" : "true"; setDraft(next); send(next); }}
        title="Click to toggle"
        style={{
          flex: 1, textAlign: "left", fontSize: "0.75rem", cursor: "pointer",
          background: on ? "rgba(0,255,136,0.12)" : "#0d2035",
          border: `1px solid ${on ? "rgba(0,255,136,0.4)" : "#1c3a52"}`,
          borderRadius: 4, color: valueColor, padding: "0.15rem 0.35rem",
        }}
      >
        {on ? "● true" : "○ false"}
      </button>
    );
  } else if (editing) {
    valueEl = (
      <input
        ref={inputRef}
        value={draft}
        onChange={(e) => setDraft(e.target.value)}
        onBlur={commit}
        onKeyDown={onKey}
        style={{
          flex: 1, background: "#0d2035", border: "1px solid #2a7fa8",
          borderRadius: 4, color: "#e6f1ff", fontSize: "0.75rem",
          padding: "0.15rem 0.3rem", outline: "none", minWidth: 0,
        }}
      />
    );
  } else {
    valueEl = (
      <span
        onClick={() => setEditing(true)}
        title={isNumeric(param) ? "Click to type · −/+ to step (Shift = ×10)" : "Click to edit"}
        style={{
          flex: 1, fontSize: "0.75rem", color: valueColor, cursor: "text",
          background: "#0d2035", borderRadius: 4, padding: "0.15rem 0.35rem",
          overflow: "hidden", textOverflow: "ellipsis", whiteSpace: "nowrap",
          border: "1px solid transparent", minWidth: 0,
        }}
      >
        {draft || <span style={{ opacity: 0.35 }}>—</span>}
      </span>
    );
  }

  return (
    <div style={{
      padding: "0.25rem 0.5rem", borderRadius: 6,
      background: status === "ok" ? "rgba(0,255,136,0.07)"
                : status === "err" ? "rgba(244,67,54,0.08)"
                : "transparent",
      transition: "background 0.3s",
    }}>
      <div style={{ display: "flex", alignItems: "center", gap: "0.3rem" }}>
        {/* Param name */}
        <span style={{
          flex: "0 0 42%", fontSize: "0.75rem",
          color: "#8ab4cc", overflow: "hidden",
          textOverflow: "ellipsis", whiteSpace: "nowrap",
        }} title={param.name}>
          {param.name}
        </span>

        {isNumeric(param) && !editing && (
          <button style={btn} onClick={(e) => nudge(-1, e)} title="Decrease (Shift = ×10)">−</button>
        )}
        {valueEl}
        {isNumeric(param) && !editing && (
          <button style={btn} onClick={(e) => nudge(1, e)} title="Increase (Shift = ×10)">+</button>
        )}

        {/* Type badge */}
        <span style={{
          fontSize: "0.6rem", opacity: 0.4, flexShrink: 0,
          width: 30, textAlign: "right",
        }}>
          {param.type}
        </span>
      </div>

      {status === "err" && message && (
        <div style={{ fontSize: "0.65rem", color: "#ff8a80", marginTop: "0.15rem", lineHeight: 1.3 }}>
          {message}
        </div>
      )}
    </div>
  );
}

function NodeSection({ canvasId, node, onSetDone }) {
  const [collapsed, setCollapsed] = useState(false);
  const shortName = node.name.replace(/^\//, "");

  return (
    <div style={{ marginBottom: "0.5rem" }}>
      {/* Node header */}
      <div
        onClick={() => setCollapsed(v => !v)}
        style={{
          display: "flex", alignItems: "center", gap: "0.35rem",
          padding: "0.25rem 0.5rem",
          background: "rgba(125,249,255,0.06)",
          borderRadius: 6,
          cursor: "pointer",
          userSelect: "none",
          fontSize: "0.78rem",
          fontWeight: 700,
          color: "#7df9ff",
          borderLeft: "2px solid rgba(125,249,255,0.4)",
        }}
      >
        <span style={{ fontSize: "0.6rem", opacity: 0.7 }}>{collapsed ? "▶" : "▼"}</span>
        <span style={{ overflow: "hidden", textOverflow: "ellipsis", whiteSpace: "nowrap" }}>
          {shortName}
        </span>
        <span style={{ marginLeft: "auto", fontSize: "0.65rem", opacity: 0.45, fontWeight: 400 }}>
          {node.params.length} param{node.params.length !== 1 ? "s" : ""}
        </span>
      </div>

      {/* Params */}
      {!collapsed && (
        <div style={{ marginTop: "0.2rem" }}>
          {node.params.map((p) => (
            <ParamRow
              key={p.name}
              canvasId={canvasId}
              nodeName={node.name}
              param={p}
              onSetDone={onSetDone}
            />
          ))}
        </div>
      )}
    </div>
  );
}

export default function RosParamPanel({ canvasId }) {
  const [nodes, setNodes]       = useState([]);
  const [loading, setLoading]   = useState(false);
  const [lastPoll, setLastPoll] = useState(null);
  const [filter, setFilter]     = useState("");
  const inFlightRef = useRef(false);

  const poll = useCallback(async () => {
    // Skip if there's no canvas or a poll is already in flight (so a slow backend
    // can't let requests stack up). Visibility gating lives in useVisiblePolling.
    if (!canvasId || inFlightRef.current) return;
    inFlightRef.current = true;
    setLoading(true);
    try {
      const res = await listRunningParams(canvasId);
      setNodes(res.nodes || []);
      setLastPoll(new Date());
    } catch {
      // keep stale data
    } finally {
      inFlightRef.current = false;
      setLoading(false);
    }
  }, [canvasId]);

  // Poll every POLL_MS while the tab is visible (a backend ROS-introspection
  // sweep runs per poll, so background tabs must not keep hammering it).
  useVisiblePolling(poll, POLL_MS);

  // Filter nodes/params by search string
  const q = filter.trim().toLowerCase();
  const filtered = nodes
    .map((n) => ({
      ...n,
      // A query that matches the node's name shows all of its parameters (typing
      // "steering_law" used to list the node with "0 params").
      params: q && !n.name.toLowerCase().includes(q)
        ? n.params.filter((p) => p.name.toLowerCase().includes(q) || p.value.toLowerCase().includes(q))
        : n.params,
    }))
    .filter((n) => !q || n.name.toLowerCase().includes(q) || n.params.length > 0);

  return (
    <div style={{
      display: "flex", flexDirection: "column", height: "100%",
      background: "#080f1a", color: "#ccc",
    }}>
      {/* Toolbar */}
      <div style={{
        display: "flex", alignItems: "center", gap: "0.4rem",
        padding: "0.4rem 0.6rem",
        borderBottom: "1px solid #1c2e3e",
        flexShrink: 0,
      }}>
        <input
          value={filter}
          onChange={(e) => setFilter(e.target.value)}
          placeholder="Filter params…"
          style={{
            flex: 1, background: "#0d2035", border: "1px solid #1c3a52",
            borderRadius: 6, color: "#e6f1ff", fontSize: "0.75rem",
            padding: "0.25rem 0.5rem", outline: "none",
          }}
        />
        <button
          onClick={poll}
          title="Refresh now"
          style={{
            background: "none", border: "1px solid #1c3a52",
            borderRadius: 6, color: "#7df9ff",
            cursor: "pointer", fontSize: "0.75rem",
            padding: "0.2rem 0.45rem", flexShrink: 0,
          }}
        >
          {loading ? "…" : "↺"}
        </button>
      </div>

      {/* Status line */}
      <div style={{
        padding: "0.2rem 0.6rem",
        fontSize: "0.65rem", opacity: 0.4,
        borderBottom: "1px solid #1c2e3e",
        flexShrink: 0,
      }}>
        {nodes.length === 0 && !loading
          ? "No running nodes found"
          : `${nodes.length} node${nodes.length !== 1 ? "s" : ""} · changes apply live · refreshes every ${POLL_MS / 1000}s`}
        {lastPoll && ` · ${lastPoll.toLocaleTimeString()}`}
      </div>

      {/* Node list */}
      <div style={{ flex: 1, overflowY: "auto", padding: "0.5rem 0.4rem" }}>
        {filtered.length === 0 && !loading && (
          <div style={{ padding: "1rem", textAlign: "center", fontSize: "0.75rem", opacity: 0.4 }}>
            {nodes.length === 0
              ? "Start a ROS2 node to see its parameters here."
              : "No params match the filter."}
          </div>
        )}
        {filtered.map((node) => (
          <NodeSection
            key={node.name}
            canvasId={canvasId}
            node={node}
            onSetDone={poll}
          />
        ))}
      </div>
    </div>
  );
}
