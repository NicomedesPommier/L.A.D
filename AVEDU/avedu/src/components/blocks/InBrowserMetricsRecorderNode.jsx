// AVEDU/avedu/src/components/blocks/InBrowserMetricsRecorderNode.jsx

import React, { useEffect, useMemo, useRef, useState } from "react";
import { Handle, Position, useStore } from "@xyflow/react";
import {
  createLiveMetricsRecorder,
  RECORDER_STATUS,
} from "../bench/liveMetricsRecorder";
import { adaptReferencePath, getCurrentTimeSec } from "../bench/rosMessageAdapters";
import { createRosTelemetrySubscriber } from "../bench/rosTelemetrySubscriber";
import { useSharedRosSubscription } from "../../hooks/useSharedRosSubscription";
import { enforceWorkspace } from "./ros2-helpers/utils";

/**
 * InBrowserMetricsRecorderNode
 *
 * Browser-side telemetry and KPI recorder.
 *
 * MVP behavior:
 * - Stores topic configuration for /odom, /planned_path, /cmd_vel, /collision.
 * - Can consume connected block data if available.
 * - Can record demo samples for UI and A/B Bench integration testing.
 * - Outputs a trial_report compatible with Controller A/B Bench.
 *
 * Live ROS 2 mode:
 * - Uses RosBridgeProvider's shared connection through useSharedRosSubscription.
 * - Receives ROS 2 telemetry without publishing to the vehicle.
 * - A missing or mismatched reference path never falls back to demo geometry.
 * - Throttles UI / React Flow updates independently of telemetry rate.
 */

const inputStyle = {
  borderRadius: "8px",
  border: "1px solid rgba(148, 163, 184, 0.35)",
  background: "rgba(15, 23, 42, 0.85)",
  color: "#e5e7eb",
  padding: "7px 8px",
};

const labelStyle = {
  display: "grid",
  gap: "4px",
  fontSize: "0.78rem",
};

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

function toBoolean(value, fallback = false) {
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

function extractReferencePathFromData(sourceData) {
  if (!sourceData) return [];

  const candidates = [
    sourceData.referencePath,
    sourceData.path,
    sourceData.plannedPath,
    sourceData.poses,
    sourceData.value,
  ];

  for (const candidate of candidates) {
    const adapted = adaptReferencePath(candidate || []);
    if (adapted.length >= 2) {
      return adapted;
    }
  }

  return [];
}

function extractOdometryFromData(sourceData) {
  if (!sourceData) return null;

  return (
    sourceData.odometry ||
    sourceData.latestOdometry ||
    sourceData.sample ||
    sourceData.pose ||
    sourceData.value ||
    null
  );
}

function extractCommandFromData(sourceData) {
  if (!sourceData) return null;

  return (
    sourceData.command ||
    sourceData.cmdVel ||
    sourceData.twist ||
    sourceData.latestCommand ||
    sourceData.value ||
    null
  );
}

function extractCollisionFromData(sourceData) {
  if (!sourceData) return null;

  return (
    sourceData.collision ||
    sourceData.latestCollision ||
    sourceData.contact ||
    sourceData.value ||
    null
  );
}

function createDemoReferencePath() {
  return [
    { x: 0, y: 0 },
    { x: 4, y: 0 },
    { x: 7, y: 2 },
    { x: 7, y: 5 },
    { x: 4, y: 7 },
    { x: 0, y: 7 },
    { x: -2, y: 4 },
    { x: 0, y: 0 },
  ];
}

function sampleDemoPath(path, progress) {
  if (!Array.isArray(path) || path.length < 2) {
    return { x: 0, y: 0, yaw: 0 };
  }

  const clamped = Math.max(0, Math.min(1, progress));
  const segmentFloat = clamped * (path.length - 1);
  const index = Math.min(Math.floor(segmentFloat), path.length - 2);
  const localT = segmentFloat - index;

  const a = path[index];
  const b = path[index + 1];

  const x = Number(a.x) + localT * (Number(b.x) - Number(a.x));
  const y = Number(a.y) + localT * (Number(b.y) - Number(a.y));
  const yaw = Math.atan2(Number(b.y) - Number(a.y), Number(b.x) - Number(a.x));

  return { x, y, yaw };
}

export default function InBrowserMetricsRecorderNode({ id, data, selected }) {
  const lastPublishedSignatureRef = useRef("");
  const lastPublishedAtRef = useRef(0);
  const lastPublishedPriorityRef = useRef("");
  const recorderRef = useRef(null);
  const telemetryRef = useRef(null);
  const livePathRef = useRef([]);
  const odomFrameRef = useRef("");
  const pathFrameRef = useRef("");
  const wasConnectedRef = useRef(false);

  // This hook consumes the existing RosBridgeProvider; it never opens a socket.
  const { connected, error: rosError, hasProvider, subscribeTopic } =
    useSharedRosSubscription();

  if (!recorderRef.current) {
    recorderRef.current = createLiveMetricsRecorder({
      referencePath: data?.referencePath || createDemoReferencePath(),
    });
  }

  const edges = useStore((store) => store.edges);
  const nodes = useStore((store) => store.nodes);

  const [recorderName, setRecorderName] = useState(
    data?.recorderName || "metrics_recorder"
  );
  // Old saved canvases continue to open in demo mode.
  const [dataSource, setDataSource] = useState(
    data?.dataSource === "live_ros2" ? "live_ros2" : "demo"
  );
  const [telemetryStatus, setTelemetryStatus] = useState({
    running: false,
    subscriptionCount: 0,
    messageCount: { odometry: 0, path: 0, command: 0, collision: 0 },
    lastReceivedAt: {},
    topics: {},
  });
  const [telemetryError, setTelemetryError] = useState("");
  const [frameWarning, setFrameWarning] = useState("");

  const [odomTopic, setOdomTopic] = useState(data?.odomTopic || "/odom");
  const [pathTopic, setPathTopic] = useState(
    data?.pathTopic || "/planned_path"
  );
  const [commandTopic, setCommandTopic] = useState(
    data?.commandTopic || "/cmd_vel"
  );
  const [collisionTopic, setCollisionTopic] = useState(
    data?.collisionTopic || "/collision"
  );

  const [controllerName, setControllerName] = useState(
    data?.controllerName || "Controller"
  );
  const [controllerType, setControllerType] = useState(
    data?.controllerType || "Custom"
  );
  const [mapName, setMapName] = useState(data?.mapName || "default-road-map");

  const [completionRadius, setCompletionRadius] = useState(
    data?.completionRadius || "0.5"
  );
  const [laneWidth, setLaneWidth] = useState(data?.laneWidth || "1.0");
  const [offRoadWidth, setOffRoadWidth] = useState(data?.offRoadWidth || "2.0");
  const [sampleThrottleSec, setSampleThrottleSec] = useState(
    data?.sampleThrottleSec || "0.02"
  );

  const [autoStopOnCompletion, setAutoStopOnCompletion] = useState(
    toBoolean(data?.autoStopOnCompletion, true)
  );

  const [stateSnapshot, setStateSnapshot] = useState(() =>
    recorderRef.current.getState()
  );

  const [lastReport, setLastReport] = useState(data?.trialReport || null);

  const pathSource = useMemo(() => {
    return getConnectedSource({
      edges,
      nodes,
      nodeId: id,
      targetHandle: "reference_path",
    });
  }, [edges, nodes, id]);

  const odomSource = useMemo(() => {
    return getConnectedSource({
      edges,
      nodes,
      nodeId: id,
      targetHandle: "odom",
    });
  }, [edges, nodes, id]);

  const commandSource = useMemo(() => {
    return getConnectedSource({
      edges,
      nodes,
      nodeId: id,
      targetHandle: "command",
    });
  }, [edges, nodes, id]);

  const collisionSource = useMemo(() => {
    return getConnectedSource({
      edges,
      nodes,
      nodeId: id,
      targetHandle: "collision",
    });
  }, [edges, nodes, id]);

  const startSource = useMemo(() => {
    return getConnectedSource({
      edges,
      nodes,
      nodeId: id,
      targetHandle: "start",
    });
  }, [edges, nodes, id]);

  const stopSource = useMemo(() => {
    return getConnectedSource({
      edges,
      nodes,
      nodeId: id,
      targetHandle: "stop",
    });
  }, [edges, nodes, id]);

  const referencePath = useMemo(() => {
    const connectedPath = extractReferencePathFromData(pathSource.data);

    if (connectedPath.length >= 2) {
      return connectedPath;
    }

    if (Array.isArray(data?.referencePath) && data.referencePath.length >= 2) {
      return data.referencePath;
    }

    return createDemoReferencePath();
  }, [pathSource.data, data?.referencePath]);

  useEffect(() => {
    recorderRef.current.configure({
      odomTopic,
      pathTopic,
      commandTopic,
      collisionTopic,
      completionRadius: toNumber(completionRadius, 0.5),
      laneWidth: toNumber(laneWidth, 1.0),
      offRoadWidth: toNumber(offRoadWidth, 2.0),
      sampleThrottleSec: toNumber(sampleThrottleSec, 0.02),
      autoStopOnCompletion,
      // Never use the mock/demo reference path for real ROS telemetry.
      referencePath: dataSource === "live_ros2" ? livePathRef.current : referencePath,
    });

    setStateSnapshot(recorderRef.current.getState());
  }, [
    dataSource,
    autoStopOnCompletion,
    odomTopic,
    pathTopic,
    commandTopic,
    collisionTopic,
    completionRadius,
    laneWidth,
    offRoadWidth,
    sampleThrottleSec,
    referencePath,
  ]);

  // Switching data sources invalidates previously recorded trials.
  useEffect(() => {
    const recorder = recorderRef.current;
    recorder.reset();
    livePathRef.current = [];
    odomFrameRef.current = "";
    pathFrameRef.current = "";
    setFrameWarning("");
    setTelemetryError("");
    setLastReport(null);
    recorder.setReferencePath(dataSource === "live_ros2" ? [] : referencePath);
    setStateSnapshot(recorder.getState());
    // Reset on data source changes only, not on each reference-path update.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [dataSource]);

  useEffect(() => {
    if (dataSource === "live_ros2") return;
    const recorder = recorderRef.current;

    const odom = extractOdometryFromData(odomSource.data);
    const command = extractCommandFromData(commandSource.data);
    const collision = extractCollisionFromData(collisionSource.data);

    if (command) {
      recorder.updateCommand(command);
    }

    if (collision) {
      recorder.updateCollision(collision);
    }

    if (odom) {
      recorder.updateOdometry(odom);
    }

    const currentState = recorder.getState();
    setStateSnapshot(currentState);

    if (currentState.lastReport && currentState.lastReport !== lastReport) {
      setLastReport(currentState.lastReport);
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [odomSource.data, commandSource.data, collisionSource.data, dataSource]);

  // A disconnected rosbridge interrupts an active live trial; it must not
  // silently be reported as a successful completed experiment.
  useEffect(() => {
    if (dataSource !== "live_ros2") {
      wasConnectedRef.current = false;
      return;
    }
    if (wasConnectedRef.current && !connected &&
        recorderRef.current.status === RECORDER_STATUS.RECORDING) {
      const report = recorderRef.current.stopTrial({
        success: false,
        reason: "rosbridge_disconnected",
      });
      setLastReport(report);
      setStateSnapshot(recorderRef.current.getState());
      setTelemetryError("ROS connection lost during the trial; report marked interrupted.");
    }
    wasConnectedRef.current = connected;
  }, [connected, dataSource]);

  // Live telemetry: a single set of subscriptions per recorder while connected.
  // Callback execution does not call setState on every incoming ROS message.
  useEffect(() => {
    if (dataSource !== "live_ros2" || !connected || !hasProvider) {
      telemetryRef.current = null;
      setTelemetryStatus((prev) => ({ ...prev, running: false, subscriptionCount: 0 }));
      return undefined;
    }

    const recorder = recorderRef.current;
    setTelemetryError("");

    const setValidatedPath = () => {
      const pathFrame = pathFrameRef.current;
      const odomFrame = odomFrameRef.current;
      if (pathFrame && odomFrame && pathFrame !== odomFrame) {
        recorder.setReferencePath([]);
        setFrameWarning(
          `Frame mismatch: path '${pathFrame}' vs odometry '${odomFrame}'. TF transformation required.`
        );
        return;
      }
      recorder.setReferencePath(livePathRef.current);
      setFrameWarning("");
    };

    const subscriber = createRosTelemetrySubscriber({
      subscribeTopic,
      resolveTopic: (topic) => enforceWorkspace(topic, {
        canvasId: data?.canvasId,
        isQCarMode: data?.isQCarMode,
      }),
      topics: {
        odometry: { name: odomTopic.trim(), messageType: "nav_msgs/Odometry" },
        path: { name: pathTopic.trim(), messageType: "nav_msgs/Path" },
        command: { name: commandTopic.trim(), messageType: "geometry_msgs/Twist" },
        collision: collisionTopic.trim()
          ? { name: collisionTopic.trim(), messageType: "std_msgs/Bool" }
          : false,
      },
      callbacks: {
        onOdometry: (message) => {
          const odomFrame = message?.header?.frame_id || "";
          if (odomFrame !== odomFrameRef.current) {
            odomFrameRef.current = odomFrame;
            setValidatedPath();
          }
          recorder.updateOdometry(message);
          // report may be generated by the engine's completion detection.
          // Periodic UI refresh below publishes it without a per-message render.
        },
        onPath: (message) => {
          const points = adaptReferencePath(message);
          livePathRef.current = points.length >= 2 ? points : [];
          pathFrameRef.current = message?.header?.frame_id || "";
          setValidatedPath();
        },
        onCommand: (message) => recorder.updateCommand(message),
        onCollision: (message) => recorder.updateCollision(message),
        onError: (error, source) => {
          setTelemetryError(`${source}: ${String(error?.message || error)}`);
        },
      },
    });

    telemetryRef.current = subscriber;
    try {
      subscriber.start();
      setTelemetryStatus(subscriber.getStatus());
    } catch (error) {
      setTelemetryError(String(error?.message || error));
    }

    return () => {
      subscriber.stop();
      if (telemetryRef.current === subscriber) telemetryRef.current = null;
    };
  }, [
    dataSource,
    connected,
    hasProvider,
    subscribeTopic,
    data?.canvasId,
    data?.isQCarMode,
    odomTopic,
    pathTopic,
    commandTopic,
    collisionTopic,
  ]);

  // UI updates at 4 Hz, independently from incoming ROS message frequency.
  useEffect(() => {
    if (dataSource !== "live_ros2") return undefined;
    const timer = setInterval(() => {
      const recorder = recorderRef.current;
      const snapshot = recorder.getState();
      setStateSnapshot(snapshot);
      if (snapshot.lastReport) setLastReport(snapshot.lastReport);
      if (telemetryRef.current) {
        setTelemetryStatus(telemetryRef.current.getStatus());
      }
    }, 250);
    return () => clearInterval(timer);
  }, [dataSource]);

  useEffect(() => {
    const startValue =
      startSource.data?.value ??
      startSource.data?.boolValue ??
      startSource.data?.tick ??
      false;

    if (startValue === true && stateSnapshot.status !== RECORDER_STATUS.RECORDING) {
      handleStart();
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [startSource.data]);

  useEffect(() => {
    const stopValue =
      stopSource.data?.value ??
      stopSource.data?.boolValue ??
      stopSource.data?.tick ??
      false;

    if (stopValue === true && stateSnapshot.status === RECORDER_STATUS.RECORDING) {
      handleStop();
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [stopSource.data]);

  const handleArm = () => {
    const state = recorderRef.current.arm({
      recorderName,
      controllerName,
      controllerType,
      mapName,
    });

    setStateSnapshot(state);
  };

  const handleStart = () => {
    if (dataSource === "live_ros2" && !connected) {
      setTelemetryError("Cannot start: rosbridge is not connected.");
      return;
    }
    if (recorderRef.current.status === RECORDER_STATUS.RECORDING) return;

    const state = recorderRef.current.startTrial({
      trialId: `${id}_trial_${Date.now()}`,
      controllerId: id,
      controllerName,
      controllerType,
      mapName,
      startPose: null,
      dataSource,
      odomTopic,
      pathTopic,
      commandTopic,
      collisionTopic,
      odomFrame: odomFrameRef.current || null,
      pathFrame: pathFrameRef.current || null,
    });

    setLastReport(null);
    setStateSnapshot(state);
  };

  const handleStop = () => {
    if (recorderRef.current.status !== RECORDER_STATUS.RECORDING) return;
    const report = recorderRef.current.stopTrial({
      success: recorderRef.current.getLiveMetrics().completionDetected,
      reason: "manual_stop",
    });

    setLastReport(report);
    setStateSnapshot(recorderRef.current.getState());
  };

  const handleReset = () => {
    const state = recorderRef.current.reset();

    recorderRef.current.configure({
      referencePath,
      odomTopic,
      pathTopic,
      commandTopic,
      collisionTopic,
      completionRadius: toNumber(completionRadius, 0.5),
      laneWidth: toNumber(laneWidth, 1.0),
      offRoadWidth: toNumber(offRoadWidth, 2.0),
      sampleThrottleSec: toNumber(sampleThrottleSec, 0.02),
      autoStopOnCompletion,
    });
    // Retain any real path already received from ROS when resetting a live trial.
    const pathIsCompatible = !(
      dataSource === "live_ros2" &&
      pathFrameRef.current &&
      odomFrameRef.current &&
      pathFrameRef.current !== odomFrameRef.current
    );
    recorderRef.current.setReferencePath(
      dataSource === "live_ros2"
        ? (pathIsCompatible ? livePathRef.current : [])
        : referencePath
    );

    setLastReport(null);
    setStateSnapshot(state);
  };

  const handleDemoSamples = () => {
    if (dataSource !== "demo") return;
    const recorder = recorderRef.current;

    if (recorder.status !== RECORDER_STATUS.RECORDING) {
      recorder.startTrial({
        trialId: `${id}_demo_${Date.now()}`,
        controllerId: id,
        controllerName,
        controllerType,
        mapName,
        startPose: { x: 0, y: 0, yaw: 0 },
      });
    }

    const baseTime = getCurrentTimeSec();
    const path = referencePath;

    for (let i = 0; i <= 80; i += 1) {
      const progress = i / 80;
      const pathSample = sampleDemoPath(path, progress);
      const noise = Math.sin(progress * Math.PI * 8) * 0.12;

      recorder.recordSample({
        t: baseTime + i * 0.1,
        x: pathSample.x + noise,
        y: pathSample.y - noise * 0.6,
        yaw: pathSample.yaw,
        speed: 0.4,
        angularZ: Math.sin(progress * Math.PI * 4) * 0.15,
        steering: Math.sin(progress * Math.PI * 4) * 0.15,
        collision: false,
        collisionCount: 0,
      });
    }

    const report = recorder.stopTrial({
      success: true,
      reason: "demo_samples",
    });

    setLastReport(report);
    setStateSnapshot(recorder.getState());
  };

  const metrics = stateSnapshot.metrics || {};
  const status = stateSnapshot.status || RECORDER_STATUS.IDLE;

  const nodePayload = useMemo(() => {
    return {
      inputType: "inBrowserMetricsRecorder",
      outputType: "trialReport",

      recorderName,
      dataSource,
      rosConnected: dataSource === "live_ros2" && connected,
      rosProviderAvailable: hasProvider,
      telemetryStatus,
      frameWarning,
      odomTopic,
      pathTopic,
      commandTopic,
      collisionTopic,

      controllerName,
      controllerType,
      mapName,

      completionRadius: toNumber(completionRadius, 0.5),
      laneWidth: toNumber(laneWidth, 1.0),
      offRoadWidth: toNumber(offRoadWidth, 2.0),
      sampleThrottleSec: toNumber(sampleThrottleSec, 0.02),
      autoStopOnCompletion,

      status,
      sampleCount: stateSnapshot.sampleCount || 0,
      referencePathCount: stateSnapshot.referencePathCount || 0,

      metrics,
      liveMetrics: metrics,

      trialReport: lastReport,
      trajectory: lastReport?.trajectory || [],
      referencePath: dataSource === "live_ros2"
        ? recorderRef.current.referencePath
        : referencePath,

      value: lastReport,
    };
  }, [
    recorderName,
    dataSource,
    connected,
    hasProvider,
    telemetryStatus,
    frameWarning,
    odomTopic,
    pathTopic,
    commandTopic,
    collisionTopic,
    controllerName,
    controllerType,
    mapName,
    completionRadius,
    laneWidth,
    offRoadWidth,
    sampleThrottleSec,
    autoStopOnCompletion,
    status,
    stateSnapshot,
    metrics,
    lastReport,
    referencePath,
  ]);

  useEffect(() => {
    const signature = safeStringify({
      recorderName: nodePayload.recorderName,
      dataSource: nodePayload.dataSource,
      rosConnected: nodePayload.rosConnected,
      frameWarning: nodePayload.frameWarning,
      odometryMessages: nodePayload.telemetryStatus?.messageCount?.odometry ?? 0,
      pathMessages: nodePayload.telemetryStatus?.messageCount?.path ?? 0,
      commandMessages: nodePayload.telemetryStatus?.messageCount?.command ?? 0,
      odomTopic: nodePayload.odomTopic,
      pathTopic: nodePayload.pathTopic,
      commandTopic: nodePayload.commandTopic,
      collisionTopic: nodePayload.collisionTopic,
      controllerName: nodePayload.controllerName,
      controllerType: nodePayload.controllerType,
      mapName: nodePayload.mapName,
      status: nodePayload.status,
      sampleCount: nodePayload.sampleCount,
      referencePathCount: nodePayload.referencePathCount,
      trialId: nodePayload.trialReport?.trialId || null,
      rmsCrossTrackError: nodePayload.metrics?.rmsCrossTrackError ?? null,
      maxCrossTrackError: nodePayload.metrics?.maxCrossTrackError ?? null,
      lapTimeSec: nodePayload.metrics?.lapTimeSec ?? null,
    });

    if (signature === lastPublishedSignatureRef.current) {
      return;
    }

    // Do not republish every /odom update through the entire React Flow graph.
    // Status transitions and final reports are published immediately.
    const prioritySignature = safeStringify({
      dataSource: nodePayload.dataSource,
      status: nodePayload.status,
      rosConnected: nodePayload.rosConnected,
      trialId: nodePayload.trialReport?.trialId ?? null,
      frameWarning: nodePayload.frameWarning,
    });
    const now = Date.now();
    const urgent = prioritySignature !== lastPublishedPriorityRef.current;
    if (!urgent && dataSource === "live_ros2" &&
        now - lastPublishedAtRef.current < 1000) {
      return;
    }

    lastPublishedSignatureRef.current = signature;
    lastPublishedPriorityRef.current = prioritySignature;
    lastPublishedAtRef.current = now;

    if (typeof data?.onChange === "function") {
      data.onChange(id, nodePayload);
    }

    if (typeof data?.onNodeDataChange === "function") {
      data.onNodeDataChange(id, nodePayload);
    }

    // Avoid including `data`; updating node data causes parent state changes.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [id, nodePayload]);

  return (
    <div
      className={`in-browser-metrics-recorder-node ${selected ? "selected" : ""}`}
      style={{
        minWidth: "340px",
        borderRadius: "14px",
        background: "rgba(15, 23, 42, 0.97)",
        color: "#e5e7eb",
        border: selected
          ? "2px solid rgba(34, 211, 238, 0.95)"
          : "1px solid rgba(34, 211, 238, 0.35)",
        boxShadow: selected
          ? "0 0 0 3px rgba(34, 211, 238, 0.22)"
          : "0 12px 30px rgba(0, 0, 0, 0.28)",
        overflow: "hidden",
      }}
    >
      <Handle type="target" position={Position.Left} id="reference_path" style={handleStyle(90, "#e5e7eb")} />
      <Handle type="target" position={Position.Left} id="odom" style={handleStyle(135, "#38bdf8")} />
      <Handle type="target" position={Position.Left} id="command" style={handleStyle(180, "#f97316")} />
      <Handle type="target" position={Position.Left} id="collision" style={handleStyle(225, "#ef4444")} />
      <Handle type="target" position={Position.Left} id="start" style={handleStyle(270, "#22c55e")} />
      <Handle type="target" position={Position.Left} id="stop" style={handleStyle(315, "#eab308")} />

      <div
        style={{
          padding: "10px 12px",
          borderBottom: "1px solid rgba(148, 163, 184, 0.24)",
          background:
            "linear-gradient(90deg, rgba(34, 211, 238, 0.24), transparent)",
        }}
      >
        <strong style={{ display: "block", fontSize: "0.95rem" }}>
          In-browser Metrics Recorder
        </strong>
        <small style={{ color: "#bae6fd" }}>
          Computes live trial KPIs from odom, path and command streams
        </small>
      </div>

      <div style={{ padding: "12px", display: "grid", gap: "9px" }}>
        <label style={labelStyle}>
          Recorder name
          <input value={recorderName} onChange={(e) => setRecorderName(e.target.value)} style={inputStyle} />
        </label>

        <label style={labelStyle}>
          Data source
          <select
            value={dataSource}
            onChange={(event) => {
              const next = event.target.value;
              if (next === "live_ros2") setAutoStopOnCompletion(false);
              setDataSource(next);
            }}
            style={inputStyle}
          >
            <option value="demo">Demo / connected blocks</option>
            <option value="live_ros2">Live ROS 2 (rosbridge)</option>
          </select>
        </label>

        {dataSource === "live_ros2" && (
          <div style={metricsBoxStyle}>
            <strong>
              ROS connection: {connected ? "Connected" : "Disconnected"}
            </strong>
            {!hasProvider && <span>No RosBridgeProvider in this view.</span>}
            {rosError && <span>Bridge error: {String(rosError.message || rosError)}</span>}
            <span>Odometry messages: {telemetryStatus.messageCount?.odometry ?? 0}</span>
            <span>Path messages: {telemetryStatus.messageCount?.path ?? 0}</span>
            <span>Command messages: {telemetryStatus.messageCount?.command ?? 0}</span>
            <span>Collision messages: {telemetryStatus.messageCount?.collision ?? 0}</span>
            {frameWarning && <span style={{ color: "#fbbf24" }}>{frameWarning}</span>}
            {telemetryError && <span style={{ color: "#fca5a5" }}>{telemetryError}</span>}
            {(!telemetryStatus.messageCount?.path || frameWarning) && (
              <span style={{ color: "#fbbf24" }}>
                Path-tracking KPIs require a real path in the same frame as odometry.
              </span>
            )}
          </div>
        )}

        <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: "8px" }}>
          <label style={labelStyle}>
            Controller
            <input value={controllerName} onChange={(e) => setControllerName(e.target.value)} style={inputStyle} />
          </label>

          <label style={labelStyle}>
            Type
            <select value={controllerType} onChange={(e) => setControllerType(e.target.value)} style={inputStyle}>
              <option value="PID">PID</option>
              <option value="Pure Pursuit">Pure Pursuit</option>
              <option value="Stanley">Stanley</option>
              <option value="Custom">Custom</option>
            </select>
          </label>
        </div>

        <label style={labelStyle}>
          Map name
          <input value={mapName} onChange={(e) => setMapName(e.target.value)} style={inputStyle} />
        </label>

        <details>
          <summary style={{ cursor: "pointer", color: "#bae6fd" }}>
            Topics and thresholds
          </summary>

          <div style={{ display: "grid", gap: "8px", marginTop: "8px" }}>
            <label style={labelStyle}>
              Odometry topic
              <input value={odomTopic} onChange={(e) => setOdomTopic(e.target.value)} style={inputStyle} />
            </label>

            <label style={labelStyle}>
              Path topic
              <input value={pathTopic} onChange={(e) => setPathTopic(e.target.value)} style={inputStyle} />
            </label>

            <label style={labelStyle}>
              Command topic
              <input value={commandTopic} onChange={(e) => setCommandTopic(e.target.value)} style={inputStyle} />
            </label>

            <label style={labelStyle}>
              Collision topic
              <input value={collisionTopic} onChange={(e) => setCollisionTopic(e.target.value)} style={inputStyle} />
            </label>

            <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: "8px" }}>
              <label style={labelStyle}>
                Finish radius
                <input value={completionRadius} onChange={(e) => setCompletionRadius(e.target.value)} style={inputStyle} />
              </label>

              <label style={labelStyle}>
                Lane width
                <input value={laneWidth} onChange={(e) => setLaneWidth(e.target.value)} style={inputStyle} />
              </label>
            </div>

            <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: "8px" }}>
              <label style={labelStyle}>
                Off-road width
                <input value={offRoadWidth} onChange={(e) => setOffRoadWidth(e.target.value)} style={inputStyle} />
              </label>

              <label style={labelStyle}>
                Throttle [s]
                <input value={sampleThrottleSec} onChange={(e) => setSampleThrottleSec(e.target.value)} style={inputStyle} />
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
                checked={autoStopOnCompletion}
                onChange={(e) => setAutoStopOnCompletion(e.target.checked)}
              />
              Auto-stop on completion
            </label>
          </div>
        </details>

        <div style={statusBoxStyle(status)}>
          <strong>Status: {status}</strong>
          <span>Samples: {stateSnapshot.sampleCount || 0}</span>
          <span>Reference path points: {stateSnapshot.referencePathCount || 0}</span>
        </div>

        <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr 1fr", gap: "6px" }}>
          <button type="button" onClick={handleArm} style={buttonStyle("#0ea5e9")}>
            Arm
          </button>
          <button
            type="button"
            onClick={handleStart}
            disabled={dataSource === "live_ros2" && !connected}
            style={{
              ...buttonStyle("#22c55e"),
              opacity: dataSource === "live_ros2" && !connected ? 0.45 : 1,
            }}
          >
            Start
          </button>
          <button type="button" onClick={handleStop} style={buttonStyle("#eab308")}>
            Stop
          </button>
        </div>

        <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr", gap: "6px" }}>
          <button type="button" onClick={handleReset} style={buttonStyle("#64748b")}>
            Reset
          </button>
          <button
            type="button"
            onClick={handleDemoSamples}
            disabled={dataSource !== "demo"}
            style={{
              ...buttonStyle("#8b5cf6"),
              opacity: dataSource === "demo" ? 1 : 0.45,
            }}
          >
            Demo samples
          </button>
        </div>

        <div style={metricsBoxStyle}>
          <strong>Live metrics</strong>
          <span>RMS CTE: {formatMetric(metrics.rmsCrossTrackError, 3)}</span>
          <span>Max CTE: {formatMetric(metrics.maxCrossTrackError, 3)}</span>
          <span>Lap time: {formatMetric(metrics.lapTimeSec, 2)} s</span>
          <span>
            Collisions: {dataSource === "live_ros2" &&
              !(telemetryStatus.messageCount?.collision > 0)
                ? "— (no collision data)"
                : (metrics.collisions ?? 0)}
          </span>
          <span>Steering smoothness: {formatMetric(metrics.steeringSmoothness, 4)}</span>
        </div>

        {lastReport && (
          <div style={reportBoxStyle}>
            <strong>Trial report ready</strong>
            <span>{lastReport.trialId}</span>
            <small>
              Output <code>trial_report</code> can feed Controller A/B Bench.
            </small>
          </div>
        )}
      </div>

      <Handle type="source" position={Position.Right} id="live_metrics" style={sourceHandleStyle(110, "#38bdf8")} />
      <Handle type="source" position={Position.Right} id="trajectory" style={sourceHandleStyle(155, "#f97316")} />
      <Handle type="source" position={Position.Right} id="trial_report" style={sourceHandleStyle(200, "#22c55e")} />
    </div>
  );
}

function formatMetric(value, digits = 3) {
  if (value == null || value === "") return "—";
  const number = Number(value);
  if (!Number.isFinite(number)) return "—";
  return number.toFixed(digits);
}

function handleStyle(top, color) {
  return {
    top,
    width: 12,
    height: 12,
    background: color,
    border: "2px solid white",
  };
}

function sourceHandleStyle(top, color) {
  return {
    top,
    width: 12,
    height: 12,
    background: color,
    border: "2px solid white",
  };
}

function buttonStyle(color) {
  return {
    border: "none",
    borderRadius: "8px",
    padding: "8px 9px",
    background: color,
    color: "white",
    cursor: "pointer",
    fontWeight: 700,
    fontSize: "0.72rem",
  };
}

function statusBoxStyle(status) {
  const active = status === RECORDER_STATUS.RECORDING;
  const completed = status === RECORDER_STATUS.COMPLETED;

  return {
    display: "grid",
    gap: "4px",
    padding: "8px",
    borderRadius: "10px",
    background: completed
      ? "rgba(34, 197, 94, 0.12)"
      : active
        ? "rgba(14, 165, 233, 0.12)"
        : "rgba(15, 23, 42, 0.7)",
    border: completed
      ? "1px solid rgba(34, 197, 94, 0.35)"
      : active
        ? "1px solid rgba(14, 165, 233, 0.35)"
        : "1px solid rgba(148, 163, 184, 0.25)",
    fontSize: "0.74rem",
  };
}

const metricsBoxStyle = {
  display: "grid",
  gap: "3px",
  padding: "8px",
  borderRadius: "10px",
  background: "rgba(2, 6, 23, 0.72)",
  border: "1px solid rgba(148, 163, 184, 0.22)",
  fontSize: "0.74rem",
};

const reportBoxStyle = {
  display: "grid",
  gap: "3px",
  padding: "8px",
  borderRadius: "10px",
  background: "rgba(34, 197, 94, 0.12)",
  border: "1px solid rgba(34, 197, 94, 0.35)",
  fontSize: "0.74rem",
};
