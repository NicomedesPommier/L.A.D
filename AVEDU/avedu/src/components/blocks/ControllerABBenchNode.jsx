// AVEDU/avedu/src/components/blocks/ControllerABBenchNode.jsx

import React, { useEffect, useMemo, useRef, useState } from "react";
import { Handle, Position, useStore } from "@xyflow/react";
import {
  createDefaultReferencePath,
  runMockControllerBenchmark,
} from "../bench/benchmarkRunner";
import ControllerScoreboard from "../bench/ControllerScoreboard";
import TrajectoryOverlay from "../bench/TrajectoryOverlay";

/**
 * ControllerABBenchNode
 *
 * Runs repeated controller benchmark trials under identical conditions:
 * - same map
 * - same reference path
 * - same start pose
 * - same number of trials
 *
 * MVP mode uses deterministic mock trajectories. Later this node can call
 * the real simulator runner and keep the same report structure.
 */

const SLOT_HANDLES = ["slot_a", "slot_b", "slot_c", "slot_d"];

function safeStringify(value) {
  try {
    return JSON.stringify(value);
  } catch (error) {
    return "";
  }
}

function toNumber(value, fallback) {
  const number = Number(value);
  return Number.isFinite(number) ? number : fallback;
}

function toBoolean(value, fallback = true) {
  if (typeof value === "boolean") return value;
  if (value === "true") return true;
  if (value === "false") return false;
  return fallback;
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

function extractTrialReportFromData(sourceData) {
  if (!sourceData) return null;

  const candidates = [
    sourceData.trialReport,
    sourceData.value,
    sourceData.report,
    sourceData.benchmarkReport,
  ];

  for (const candidate of candidates) {
    if (
      candidate &&
      typeof candidate === "object" &&
      Array.isArray(candidate.trajectory)
    ) {
      return candidate;
    }
  }

  return null;
}

function scoreLiveTrialReport(trialReport) {
  const rms = toNumber(trialReport?.rmsCrossTrackError, 999);
  const max = toNumber(trialReport?.maxCrossTrackError, 999);
  const lap = toNumber(trialReport?.lapTimeSec, 999);
  const collisions = toNumber(trialReport?.collisions, 0);
  const smoothness = toNumber(trialReport?.steeringSmoothness, 0);

  return rms + 0.5 * max + 0.02 * lap + 5.0 * collisions + 0.25 * smoothness;
}

function buildLiveRecorderBenchmarkReport({
  benchmarkId,
  benchName,
  mapName,
  startPose,
  trialReports,
}) {
  const startTime =
    typeof performance !== "undefined" && performance.now
      ? performance.now()
      : Date.now();

  const trials = trialReports.map((trialReport, index) => {
    const controllerId =
      trialReport.controllerId ||
      trialReport.metadata?.controllerId ||
      `live_controller_${index + 1}`;

    const controllerName =
      trialReport.controllerName ||
      trialReport.metadata?.controllerName ||
      `Live Controller ${index + 1}`;

    const controllerType =
      trialReport.controllerType ||
      trialReport.metadata?.controllerType ||
      "Custom";

    return {
      ...trialReport,
      trialId: trialReport.trialId || `live_trial_${index + 1}`,
      controllerId,
      controllerName,
      controllerType,
      success: trialReport.success !== false,
      trajectory: trialReport.trajectory || [],
      metrics: trialReport.metrics || {},
    };
  });

  const controllers = trials
    .map((trial) => {
      const score = scoreLiveTrialReport(trial);

      return {
        controllerId: trial.controllerId,
        controllerName: trial.controllerName,
        controllerType: trial.controllerType,

        trials: 1,
        trialCount: 1,
        successRate: trial.success ? 1 : 0,
        successPercent: trial.success ? 100 : 0,

        rmsCrossTrackError: trial.rmsCrossTrackError,
        maxCrossTrackError: trial.maxCrossTrackError,
        lapTimeSec: trial.lapTimeSec,
        collisions: trial.collisions,
        steeringSmoothness: trial.steeringSmoothness,

        score,
        trialMetrics: [trial],
        trialsData: [trial],
      };
    })
    .sort((a, b) => a.score - b.score)
    .map((controller, index) => ({
      ...controller,
      rank: index + 1,
    }));

  const endTime =
    typeof performance !== "undefined" && performance.now
      ? performance.now()
      : Date.now();

  return {
    benchmarkId,
    benchName,
    mapName,
    mode: "live_recorder",
    metricsSource: "in_browser_metrics_recorder",

    generatedAt: new Date().toISOString(),
    rankingTimeMs: Math.max(0, endTime - startTime),

    trialsPerController: 1,
    controllerCount: controllers.length,
    trialCount: trials.length,

    startPose,
    referencePath:
      trials[0]?.referencePath && trials[0].referencePath.length >= 2
        ? trials[0].referencePath
        : createDefaultReferencePath(),

    controllers,
    trials,

    bestController: controllers[0] || null,
  };
}

function normalizeCandidateFromSlot(slotData, index) {
  const value = slotData?.value || slotData || {};

  return {
    controllerId:
      value.controllerId ||
      slotData?.controllerId ||
      slotData?.slotId ||
      `controller_slot_${index + 1}`,
    controllerName:
      value.controllerName ||
      slotData?.controllerName ||
      slotData?.slotName ||
      `Controller ${String.fromCharCode(65 + index)}`,
    controllerType:
      value.controllerType || slotData?.controllerType || "Custom",
    enabled: toBoolean(value.enabled ?? slotData?.enabled, true),
    slotColor: value.slotColor || slotData?.slotColor || "#38bdf8",
    sourceNodeId: value.sourceNodeId || slotData?.sourceNodeId || "",
    sourceHandle: value.sourceHandle || slotData?.sourceHandle || "",
    config: value.config || slotData?.config || {},
  };
}

function getConnectedControllerCandidates({ edges, nodes, nodeId }) {
  return SLOT_HANDLES.map((handle, index) => {
    const connected = getConnectedSource({
      edges,
      nodes,
      nodeId,
      targetHandle: handle,
    });

    if (!connected.node) {
      return null;
    }

    return normalizeCandidateFromSlot(connected.data, index);
  }).filter(Boolean);
}

export default function ControllerABBenchNode({ id, data, selected }) {
  const lastPublishedSignatureRef = useRef("");
  const edges = useStore((store) => store.edges);
  const nodes = useStore((store) => store.nodes);

  const [benchName, setBenchName] = useState(
    data?.benchName || "Controller A/B Bench"
  );
  const [mapName, setMapName] = useState(data?.mapName || "default-road-map");
  const [trialsPerController, setTrialsPerController] = useState(
    data?.trialsPerController || "3"
  );
  const [sampleDtSec, setSampleDtSec] = useState(data?.sampleDtSec || "0.1");
  const [seed, setSeed] = useState(data?.seed || "controller-ab-bench");
  const [benchmarkMode, setBenchmarkMode] = useState(
    data?.benchmarkMode || "mock"
  );
  const [startX, setStartX] = useState(data?.startPose?.x ?? "0.0");
  const [startY, setStartY] = useState(data?.startPose?.y ?? "0.0");
  const [startYaw, setStartYaw] = useState(data?.startPose?.yaw ?? "0.0");
  const [showPreview, setShowPreview] = useState(
    toBoolean(data?.showPreview, true)
  );
  const [lastReport, setLastReport] = useState(data?.benchmarkReport || null);
  const [selectedControllerId, setSelectedControllerId] = useState("");

  const connectedCandidates = useMemo(() => {
    return getConnectedControllerCandidates({
      edges,
      nodes,
      nodeId: id,
    });
  }, [edges, nodes, id]);

  const enabledCandidates = useMemo(() => {
    return connectedCandidates.filter((candidate) => candidate.enabled !== false);
  }, [connectedCandidates]);

  const trialReportSource = useMemo(() => {
    return getConnectedSource({
      edges,
      nodes,
      nodeId: id,
      targetHandle: "trial_report",
    });
  }, [edges, nodes, id]);

  const connectedTrialReport = useMemo(() => {
    return extractTrialReportFromData(trialReportSource.data);
  }, [trialReportSource.data]);
  const liveTrialReports = useMemo(() => {
    return connectedTrialReport ? [connectedTrialReport] : [];
  }, [connectedTrialReport]);

  const referencePath = useMemo(() => {
    return data?.referencePath || createDefaultReferencePath();
  }, [data?.referencePath]);

  const canRun =
    benchmarkMode === "live_recorder"
      ? liveTrialReports.length > 0
      : enabledCandidates.length > 0;

  const runBenchmark = () => {
    if (!canRun) {
      return;
    }

    if (benchmarkMode === "live_recorder") {
      const report = buildLiveRecorderBenchmarkReport({
        benchmarkId: `${id}_live_${Date.now()}`,
        benchName,
        mapName,
        startPose: {
          x: toNumber(startX, 0),
          y: toNumber(startY, 0),
          yaw: toNumber(startYaw, 0),
        },
        trialReports: liveTrialReports,
      });

      setLastReport(report);

      if (!selectedControllerId && report.controllers?.length > 0) {
        setSelectedControllerId(report.controllers[0].controllerId);
      }

      return;
    }

    const report = runMockControllerBenchmark({
      benchmarkId: `${id}_${Date.now()}`,
      controllers: enabledCandidates,
      referencePath,
      trialsPerController: Math.max(
        1,
        Math.round(toNumber(trialsPerController, 3))
      ),
      seed,
      sampleDtSec: Math.max(0.02, toNumber(sampleDtSec, 0.1)),
    });

    const enrichedReport = {
      ...report,
      benchName,
      mapName,
      mode: "mock",
      startPose: {
        x: toNumber(startX, 0),
        y: toNumber(startY, 0),
        yaw: toNumber(startYaw, 0),
      },
    };

    setLastReport(enrichedReport);

    if (!selectedControllerId && enrichedReport.controllers?.length > 0) {
      setSelectedControllerId(enrichedReport.controllers[0].controllerId);
    }
  };

  const bestController = lastReport?.controllers?.[0] || null;

  const nodePayload = useMemo(() => {
    return {
      inputType: "controllerABBench",
      outputType: "benchmarkReport",

      benchName,
      mapName,
      benchmarkMode,
      liveTrialReports,
      trialsPerController: Math.max(
        1,
        Math.round(toNumber(trialsPerController, 3))
      ),
      sampleDtSec: Math.max(0.02, toNumber(sampleDtSec, 0.1)),
      seed,
      startPose: {
        x: toNumber(startX, 0),
        y: toNumber(startY, 0),
        yaw: toNumber(startYaw, 0),
      },

      connectedControllers: connectedCandidates,
      enabledControllers: enabledCandidates,
      controllerCount: connectedCandidates.length,
      enabledControllerCount: enabledCandidates.length,

      trialReportInputConnected: Boolean(connectedTrialReport),
      connectedTrialReport,
      connectedTrialReports: liveTrialReports,

      benchmarkReport: lastReport,
      scoreboard: lastReport?.controllers || [],
      trajectories: lastReport?.trials || [],
      bestController,

      value: lastReport,
    };
  }, [
    benchName,
    mapName,
    trialsPerController,
    sampleDtSec,
    seed,
    startX,
    startY,
    startYaw,
    connectedCandidates,
    enabledCandidates,
    connectedTrialReport,
    lastReport,
    bestController,
  ]);

  useEffect(() => {
    const signature = safeStringify({
      benchName: nodePayload.benchName,
      mapName: nodePayload.mapName,
      benchmarkMode: nodePayload.benchmarkMode,
      trialsPerController: nodePayload.trialsPerController,
      sampleDtSec: nodePayload.sampleDtSec,
      seed: nodePayload.seed,
      startPose: nodePayload.startPose,
      connectedControllers: nodePayload.connectedControllers,
      enabledControllers: nodePayload.enabledControllers,
      controllerCount: nodePayload.controllerCount,
      enabledControllerCount: nodePayload.enabledControllerCount,
      trialReportId: nodePayload.connectedTrialReport?.trialId || null,
      trialReportInputConnected: nodePayload.trialReportInputConnected,
      benchmarkId: nodePayload.benchmarkReport?.benchmarkId || null,
      bestControllerId: nodePayload.bestController?.controllerId || null,
    });

    if (signature === lastPublishedSignatureRef.current) {
      return;
    }

    lastPublishedSignatureRef.current = signature;

    if (typeof data?.onChange === "function") {
      data.onChange(id, nodePayload);
    }

    if (typeof data?.onNodeDataChange === "function") {
      data.onNodeDataChange(id, nodePayload);
    }

    // Intentionally do not include `data` as a dependency.
    // Updating node data changes `data`, which would otherwise create
    // an infinite update loop through BlockCanvas.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [id, nodePayload]);

  return (
    <div
      className={`controller-ab-bench-node ${selected ? "selected" : ""}`}
      style={{
        minWidth: showPreview ? "980px" : "360px",
	maxWidth: showPreview ? "1080px" : "420px",
        borderRadius: "16px",
        background: "rgba(2, 6, 23, 0.97)",
        color: "#e5e7eb",
        border: selected
          ? "2px solid rgba(56, 189, 248, 0.9)"
          : "1px solid rgba(148, 163, 184, 0.30)",
        boxShadow: selected
          ? "0 0 0 3px rgba(56, 189, 248, 0.25)"
          : "0 14px 40px rgba(0, 0, 0, 0.35)",
        overflow: "hidden",
      }}
    >
      {SLOT_HANDLES.map((handle, index) => (
        <Handle
          key={handle}
          type="target"
          position={Position.Left}
          id={handle}
          style={{
            top: 86 + index * 42,
            width: 12,
            height: 12,
            background: "#38bdf8",
            border: "2px solid white",
          }}
        />
      ))}
      
      <Handle
	type="target"
	position={Position.Left}
	id="trial_report"
	style={{
	  top: 254,
	  width: 12,
	  height: 12,
	  background: "#22c55e",
	  border: "2px solid white",
	}}
      />

      <div
        style={{
          padding: "12px 14px",
          borderBottom: "1px solid rgba(148, 163, 184, 0.24)",
          background:
            "linear-gradient(90deg, rgba(56, 189, 248, 0.25), rgba(168, 85, 247, 0.10), transparent)",
        }}
      >
        <strong style={{ display: "block", fontSize: "1rem" }}>
          Controller A/B Bench
        </strong>
        <small style={{ color: "#cbd5e1" }}>
          Repeated controller trials with scoreboard and trajectory overlay
        </small>
      </div>

      <div
        style={{
          display: "grid",
          gridTemplateColumns: showPreview ? "300px minmax(0, 1fr)" : "1fr",
          gap: "12px",
          padding: "12px",
        }}
      >
        <div style={{ display: "grid", gap: "10px", alignContent: "start" }}>
          <label style={{ display: "grid", gap: "4px", fontSize: "0.78rem" }}>
            Bench name
            <input
              value={benchName}
              onChange={(event) => setBenchName(event.target.value)}
              style={inputStyle}
            />
          </label>

          <label style={{ display: "grid", gap: "4px", fontSize: "0.78rem" }}>
            Map name
            <input
              value={mapName}
              onChange={(event) => setMapName(event.target.value)}
              style={inputStyle}
            />
          </label>
          
          <label style={labelStyle}>
	    Benchmark mode
	    <select
	      value={benchmarkMode}
	      onChange={(event) => setBenchmarkMode(event.target.value)}
	      style={inputStyle}
	    >
	      <option value="mock">Mock simulated trials</option>
	      <option value="live_recorder">Live recorder report</option>
	    </select>
	  </label>

          <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: "8px" }}>
            <label style={labelStyle}>
              Trials N
              <input
                value={trialsPerController}
                onChange={(event) => setTrialsPerController(event.target.value)}
                style={inputStyle}
              />
            </label>

            <label style={labelStyle}>
              dt [s]
              <input
                value={sampleDtSec}
                onChange={(event) => setSampleDtSec(event.target.value)}
                style={inputStyle}
              />
            </label>
          </div>

          <label style={labelStyle}>
            Random seed
            <input
              value={seed}
              onChange={(event) => setSeed(event.target.value)}
              style={inputStyle}
            />
          </label>

          <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr 1fr", gap: "8px" }}>
            <label style={labelStyle}>
              x
              <input
                value={startX}
                onChange={(event) => setStartX(event.target.value)}
                style={inputStyle}
              />
            </label>

            <label style={labelStyle}>
              y
              <input
                value={startY}
                onChange={(event) => setStartY(event.target.value)}
                style={inputStyle}
              />
            </label>

            <label style={labelStyle}>
              yaw
              <input
                value={startYaw}
                onChange={(event) => setStartYaw(event.target.value)}
                style={inputStyle}
              />
            </label>
          </div>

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
              checked={showPreview}
              onChange={(event) => setShowPreview(event.target.checked)}
            />
            Show preview
          </label>

          <div style={statusBoxStyle(canRun)}>
	    {benchmarkMode === "live_recorder" ? (
	      <>
	        <strong>
		  {liveTrialReports.length} live trial report
		  {liveTrialReports.length === 1 ? "" : "s"}
	        </strong>
	        <span style={{ color: "#cbd5e1" }}>
		  Connect In-browser Metrics Recorder to trial_report.
	        </span>
	      </>
	    ) : (
	      <>
	        <strong>
		  {enabledCandidates.length} active controller
		  {enabledCandidates.length === 1 ? "" : "s"}
	        </strong>
	        <span style={{ color: "#cbd5e1" }}>
		  Connect Controller Slot blocks to slot A–D.
	        </span>
	      </>
	    )}
	  </div>
          
          {connectedTrialReport && (
	  <div
	    style={{
	      marginTop: "6px",
	      padding: "6px 8px",
	      borderRadius: "8px",
	      background: "rgba(34, 197, 94, 0.12)",
	      border: "1px solid rgba(34, 197, 94, 0.35)",
	      color: "#bbf7d0",
	      fontSize: "0.72rem",
	    }}
	  >
	    Live trial report connected:{" "}
	    <strong>
	      {connectedTrialReport.controllerName || connectedTrialReport.trialId}
	    </strong>
	  </div>
	)}

          <button
            type="button"
            onClick={runBenchmark}
            disabled={!canRun}
            style={{
              border: "none",
              borderRadius: "10px",
              padding: "10px 12px",
              cursor: canRun ? "pointer" : "not-allowed",
              background: canRun
                ? "linear-gradient(90deg, #38bdf8, #8b5cf6)"
                : "rgba(148, 163, 184, 0.25)",
              color: "white",
              fontWeight: 700,
            }}
          >
            {benchmarkMode === "live_recorder" ? "Build live report" : "Run N trials"}
          </button>

          {bestController && (
            <div style={bestBoxStyle}>
              <strong>Best controller</strong>
              <span>{bestController.controllerName}</span>
              <small>
                score: {Number(bestController.score).toFixed(4)}
              </small>
            </div>
          )}
        </div>

        {showPreview && (
          <div style={{ display: "grid", gap: "12px", minWidth: 0 }}>
            <ControllerScoreboard
              report={lastReport}
              selectedControllerId={selectedControllerId}
              onSelectController={(controller) =>
                setSelectedControllerId(controller.controllerId)
              }
              showDetails={true}
            />

            <TrajectoryOverlay
              report={lastReport}
              selectedControllerId={selectedControllerId}
              onSelectController={(controller) =>
                setSelectedControllerId(controller.controllerId)
              }
              width={620}
              height={340}
              showAllTrials={true}
            />
          </div>
        )}
      </div>

      <Handle
        type="source"
        position={Position.Right}
        id="benchmark_report"
        style={{
          top: 90,
          width: 12,
          height: 12,
          background: "#a855f7",
          border: "2px solid white",
        }}
      />

      <Handle
        type="source"
        position={Position.Right}
        id="scoreboard"
        style={{
          top: 132,
          width: 12,
          height: 12,
          background: "#22c55e",
          border: "2px solid white",
        }}
      />

      <Handle
        type="source"
        position={Position.Right}
        id="trajectories"
        style={{
          top: 174,
          width: 12,
          height: 12,
          background: "#f97316",
          border: "2px solid white",
        }}
      />

      <Handle
        type="source"
        position={Position.Right}
        id="best_controller"
        style={{
          top: 216,
          width: 12,
          height: 12,
          background: "#eab308",
          border: "2px solid white",
        }}
      />
    </div>
  );
}

const labelStyle = {
  display: "grid",
  gap: "4px",
  fontSize: "0.78rem",
};

const inputStyle = {
  borderRadius: "8px",
  border: "1px solid rgba(148, 163, 184, 0.35)",
  background: "rgba(15, 23, 42, 0.85)",
  color: "#e5e7eb",
  padding: "7px 8px",
};

function statusBoxStyle(active) {
  return {
    display: "grid",
    gap: "5px",
    padding: "8px",
    borderRadius: "10px",
    background: active
      ? "rgba(34, 197, 94, 0.12)"
      : "rgba(248, 113, 113, 0.10)",
    border: active
      ? "1px solid rgba(34, 197, 94, 0.35)"
      : "1px solid rgba(248, 113, 113, 0.30)",
    fontSize: "0.75rem",
  };
}

const bestBoxStyle = {
  display: "grid",
  gap: "4px",
  padding: "9px",
  borderRadius: "10px",
  background: "rgba(234, 179, 8, 0.12)",
  border: "1px solid rgba(234, 179, 8, 0.35)",
  fontSize: "0.78rem",
};
