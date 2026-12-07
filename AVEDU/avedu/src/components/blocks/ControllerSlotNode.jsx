// AVEDU/avedu/src/components/blocks/ControllerSlotNode.jsx

import React, { useEffect, useMemo, useRef, useState } from "react";
import { Handle, Position, useStore } from "@xyflow/react";

/**
 * ControllerSlotNode
 *
 * Controller A/B Bench adapter block.
 *
 * This block accepts a connected controller block such as:
 * - PID Controller
 * - Pure Pursuit
 * - Stanley
 * - Custom controller
 *
 * It exposes a normalized controllerCandidate object that can be consumed
 * by the Controller A/B Bench block.
 */

const CONTROLLER_TYPES = [
  { value: "PID", label: "PID" },
  { value: "Pure Pursuit", label: "Pure Pursuit" },
  { value: "Stanley", label: "Stanley" },
  { value: "Custom", label: "Custom" },
];

const SLOT_COLORS = [
  { value: "#38bdf8", label: "Blue" },
  { value: "#f97316", label: "Orange" },
  { value: "#22c55e", label: "Green" },
  { value: "#a855f7", label: "Purple" },
  { value: "#ef4444", label: "Red" },
  { value: "#eab308", label: "Yellow" },
];

function safeStringify(value) {
  try {
    return JSON.stringify(value);
  } catch (error) {
    return "";
  }
}

function toBoolean(value, fallback = true) {
  if (typeof value === "boolean") return value;
  if (value === "true") return true;
  if (value === "false") return false;
  return fallback;
}

function inferControllerType(sourceData, fallbackType) {
  const candidates = [
    sourceData?.controllerType,
    sourceData?.inputType,
    sourceData?.outputType,
    sourceData?.label,
    sourceData?.name,
    sourceData?.nodeType,
  ]
    .filter(Boolean)
    .map((value) => String(value).toLowerCase());

  if (candidates.some((value) => value.includes("stanley"))) {
    return "Stanley";
  }

  if (
    candidates.some(
      (value) => value.includes("pure") || value.includes("pursuit")
    )
  ) {
    return "Pure Pursuit";
  }

  if (candidates.some((value) => value.includes("pid"))) {
    return "PID";
  }

  return fallbackType || "Custom";
}

function buildControllerConfig(sourceData) {
  if (!sourceData) {
    return {};
  }

  return {
    inputType: sourceData.inputType,
    outputType: sourceData.outputType,
    controllerType: sourceData.controllerType,
    kp: sourceData.kp,
    ki: sourceData.ki,
    kd: sourceData.kd,
    lookahead: sourceData.lookahead,
    wheelbase: sourceData.wheelbase,
    maxSteering: sourceData.maxSteering,
    maxSpeed: sourceData.maxSpeed,
    value: sourceData.value,
    action: sourceData.action,
    command: sourceData.command,
  };
}

function getConnectedSource({ edges, nodes, nodeId, targetHandle }) {
  const incomingEdge = edges.find((edge) => {
    return edge.target === nodeId && edge.targetHandle === targetHandle;
  });

  if (!incomingEdge) {
    return {
      edge: null,
      node: null,
      data: null,
      sourceHandle: "",
    };
  }

  const sourceNode = nodes.find((node) => node.id === incomingEdge.source);

  return {
    edge: incomingEdge,
    node: sourceNode || null,
    data: sourceNode?.data || null,
    sourceHandle: incomingEdge.sourceHandle || "",
  };
}

export default function ControllerSlotNode({ id, data, selected }) {
  const lastPublishedSignatureRef = useRef("");
  const edges = useStore((store) => store.edges);
  const nodes = useStore((store) => store.nodes);

  const [slotName, setSlotName] = useState(
    data?.slotName || data?.controllerName || "Controller A"
  );
  const [controllerType, setControllerType] = useState(
    data?.controllerType || "PID"
  );
  const [enabled, setEnabled] = useState(toBoolean(data?.enabled, true));
  const [slotColor, setSlotColor] = useState(data?.slotColor || "#38bdf8");
  const [notes, setNotes] = useState(data?.notes || "");

  const connected = useMemo(() => {
    return getConnectedSource({
      edges,
      nodes,
      nodeId: id,
      targetHandle: "controller_in",
    });
  }, [edges, nodes, id]);

  const resolvedControllerType = useMemo(() => {
    return inferControllerType(connected.data, controllerType);
  }, [connected.data, controllerType]);

  const controllerCandidate = useMemo(() => {
    const sourceData = connected.data;

    return {
      type: "controllerCandidate",
      inputType: "controllerSlot",
      outputType: "controllerCandidate",

      controllerId: id,
      slotId: id,
      slotName,
      controllerName: slotName,
      controllerType: resolvedControllerType,
      enabled,
      slotColor,
      notes,

      sourceConnected: Boolean(connected.node),
      sourceNodeId: connected.node?.id || "",
      sourceHandle: connected.sourceHandle || "",
      sourceNodeType: sourceData?.inputType || sourceData?.nodeType || "",

      config: buildControllerConfig(sourceData),

      value: {
        controllerId: id,
        controllerName: slotName,
        controllerType: resolvedControllerType,
        enabled,
        slotColor,
        sourceNodeId: connected.node?.id || "",
        sourceHandle: connected.sourceHandle || "",
        config: buildControllerConfig(sourceData),
      },
    };
  }, [
    id,
    slotName,
    resolvedControllerType,
    enabled,
    slotColor,
    notes,
    connected.node,
    connected.sourceHandle,
    connected.data,
  ]);

  useEffect(() => {
    const signature = safeStringify({
      controllerId: controllerCandidate.controllerId,
      slotName: controllerCandidate.slotName,
      controllerName: controllerCandidate.controllerName,
      controllerType: controllerCandidate.controllerType,
      enabled: controllerCandidate.enabled,
      slotColor: controllerCandidate.slotColor,
      sourceConnected: controllerCandidate.sourceConnected,
      sourceNodeId: controllerCandidate.sourceNodeId,
      sourceHandle: controllerCandidate.sourceHandle,
      sourceNodeType: controllerCandidate.sourceNodeType,
      config: controllerCandidate.config,
    });

    if (signature === lastPublishedSignatureRef.current) {
      return;
    }

    lastPublishedSignatureRef.current = signature;

    if (typeof data?.onChange === "function") {
      data.onChange(id, controllerCandidate);
    }

    if (typeof data?.onNodeDataChange === "function") {
      data.onNodeDataChange(id, controllerCandidate);
    }

    // Intentionally do not include `data` as a dependency.
    // Updating node data changes `data`, which would otherwise create
    // an infinite update loop through BlockCanvas.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [id, controllerCandidate]);

  return (
    <div
      className={`controller-slot-node ${selected ? "selected" : ""}`}
      style={{
        border: `2px solid ${slotColor}`,
        borderRadius: "14px",
        background: "rgba(15, 23, 42, 0.96)",
        color: "#e5e7eb",
        minWidth: "260px",
        boxShadow: selected
          ? `0 0 0 3px ${slotColor}55`
          : "0 12px 30px rgba(0, 0, 0, 0.28)",
        overflow: "hidden",
      }}
    >
      <Handle
        type="target"
        position={Position.Left}
        id="controller_in"
        style={{
          width: 12,
          height: 12,
          background: slotColor,
          border: "2px solid white",
        }}
      />

      <div
        style={{
          padding: "10px 12px",
          borderBottom: "1px solid rgba(148, 163, 184, 0.25)",
          background: `linear-gradient(90deg, ${slotColor}33, transparent)`,
        }}
      >
        <strong style={{ display: "block", fontSize: "0.95rem" }}>
          Controller Slot
        </strong>
        <small style={{ color: "#cbd5e1" }}>
          Candidate adapter for A/B Bench
        </small>
      </div>

      <div style={{ padding: "12px", display: "grid", gap: "10px" }}>
        <label style={{ display: "grid", gap: "4px", fontSize: "0.78rem" }}>
          Slot name
          <input
            value={slotName}
            onChange={(event) => setSlotName(event.target.value)}
            placeholder="PID baseline"
            style={{
              borderRadius: "8px",
              border: "1px solid rgba(148, 163, 184, 0.35)",
              background: "rgba(15, 23, 42, 0.85)",
              color: "#e5e7eb",
              padding: "7px 8px",
            }}
          />
        </label>

        <label style={{ display: "grid", gap: "4px", fontSize: "0.78rem" }}>
          Controller type
          <select
            value={controllerType}
            onChange={(event) => setControllerType(event.target.value)}
            style={{
              borderRadius: "8px",
              border: "1px solid rgba(148, 163, 184, 0.35)",
              background: "rgba(15, 23, 42, 0.85)",
              color: "#e5e7eb",
              padding: "7px 8px",
            }}
          >
            {CONTROLLER_TYPES.map((type) => (
              <option key={type.value} value={type.value}>
                {type.label}
              </option>
            ))}
          </select>
        </label>

        <label style={{ display: "grid", gap: "4px", fontSize: "0.78rem" }}>
          Slot color
          <select
            value={slotColor}
            onChange={(event) => setSlotColor(event.target.value)}
            style={{
              borderRadius: "8px",
              border: "1px solid rgba(148, 163, 184, 0.35)",
              background: "rgba(15, 23, 42, 0.85)",
              color: "#e5e7eb",
              padding: "7px 8px",
            }}
          >
            {SLOT_COLORS.map((color) => (
              <option key={color.value} value={color.value}>
                {color.label}
              </option>
            ))}
          </select>
        </label>

        <label
          style={{
            display: "flex",
            alignItems: "center",
            gap: "8px",
            fontSize: "0.78rem",
          }}
        >
          <input
            type="checkbox"
            checked={enabled}
            onChange={(event) => setEnabled(event.target.checked)}
          />
          Include in benchmark
        </label>

        <label style={{ display: "grid", gap: "4px", fontSize: "0.78rem" }}>
          Notes
          <textarea
            value={notes}
            onChange={(event) => setNotes(event.target.value)}
            placeholder="e.g., Kp=1.0, Ki=0.0, Kd=0.1"
            rows={2}
            style={{
              borderRadius: "8px",
              border: "1px solid rgba(148, 163, 184, 0.35)",
              background: "rgba(15, 23, 42, 0.85)",
              color: "#e5e7eb",
              padding: "7px 8px",
              resize: "vertical",
            }}
          />
        </label>

        <div
          style={{
            display: "grid",
            gap: "5px",
            padding: "8px",
            borderRadius: "10px",
            background: connected.node
              ? "rgba(34, 197, 94, 0.12)"
              : "rgba(248, 113, 113, 0.10)",
            border: connected.node
              ? "1px solid rgba(34, 197, 94, 0.35)"
              : "1px solid rgba(248, 113, 113, 0.30)",
            fontSize: "0.75rem",
          }}
        >
          <strong>
            {connected.node ? "Controller connected" : "No controller connected"}
          </strong>
          <span style={{ color: "#cbd5e1" }}>
            Resolved type: <code>{resolvedControllerType}</code>
          </span>
          {connected.node && (
            <span style={{ color: "#cbd5e1" }}>
              Source: <code>{connected.node.id}</code>
            </span>
          )}
        </div>
      </div>

      <Handle
        type="source"
        position={Position.Right}
        id="controller"
        style={{
          width: 12,
          height: 12,
          background: slotColor,
          border: "2px solid white",
        }}
      />
    </div>
  );
}
