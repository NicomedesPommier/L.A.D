// Static port contracts for known L.A.D. blocks.
// IMPORTANT: Unknown ports are intentionally not rejected; this registry is
// conservative until the actual handle contracts for every block are reviewed.

export const DATA_TYPES = Object.freeze({
  ANY: "any",
  NUMBER: "number",
  BOOLEAN: "boolean",
  STRING: "string",
  ROS_ODOMETRY: "nav_msgs/msg/Odometry",
  ROS_PATH: "nav_msgs/msg/Path",
  ROS_TWIST: "geometry_msgs/msg/Twist",
  ROS_ACKERMANN: "ackermann_msgs/msg/AckermannDrive",
  ROS_BOOL: "std_msgs/msg/Bool",
  CONTROLLER_COMMAND: "lad/controller-command",
  CONTROLLER_CANDIDATE: "lad/controller-candidate",
  TRIAL_REPORT: "lad/trial-report",
  BENCHMARK_REPORT: "lad/benchmark-report",
  METRICS: "lad/live-metrics",
  TRAJECTORY: "lad/trajectory",
  SCOREBOARD: "lad/scoreboard",
});

const T = DATA_TYPES;
const accept = (types, required = false) => ({
  accepts: Array.isArray(types) ? types : [types],
  required,
});
const emit = (type) => ({ emits: type });

export const BLOCK_TYPE_REGISTRY = Object.freeze({
  toCode: {
    // ConvertToCode consumes generated code from different ROS blocks.
    inputs: { in: accept(T.ANY) },
    outputs: { out: emit(T.ANY) },
  },
  controllerSlot: {
    // PID, Pure Pursuit, Stanley and custom blocks may use different data
    // structures. Unrecognized source contracts will be checked later.
    inputs: { controller_in: accept([T.CONTROLLER_COMMAND, T.NUMBER, T.CONTROLLER_CANDIDATE]) },
    outputs: { controller: emit(T.CONTROLLER_CANDIDATE) },
  },
  parameterSweep: {
    inputs: { trial_report: accept(T.TRIAL_REPORT) },
    outputs: {
      sweep_report: emit("lad/parameter-sweep-report"),
      best_params: emit("lad/parameter-parameters"),
      next_params: emit("lad/parameter-parameters"),
    },
  },
  controllerABBench: {
    inputs: {
      slot_a: accept(T.CONTROLLER_CANDIDATE),
      slot_b: accept(T.CONTROLLER_CANDIDATE),
      slot_c: accept(T.CONTROLLER_CANDIDATE),
      slot_d: accept(T.CONTROLLER_CANDIDATE),
      trial_report: accept(T.TRIAL_REPORT),
    },
    outputs: {
      benchmark_report: emit(T.BENCHMARK_REPORT),
      scoreboard: emit(T.SCOREBOARD),
      trajectories: emit(T.TRAJECTORY),
      best_controller: emit(T.CONTROLLER_CANDIDATE),
    },
  },
  trialArchive: {
    inputs: {
      trial_report: accept(T.TRIAL_REPORT),
      sweep_context: accept("lad/parameter-sweep-report"),
    },
    outputs: {
      archive: emit("lad/trial-archive"),
      latest_trial: emit("lad/trial-manifest"),
    },
  },
  inBrowserMetricsRecorder: {
    inputs: {
      reference_path: accept(T.ROS_PATH),
      odom: accept(T.ROS_ODOMETRY),
      command: accept([T.ROS_TWIST, T.ROS_ACKERMANN, T.CONTROLLER_COMMAND]),
      collision: accept(T.ROS_BOOL),
      start: accept(T.BOOLEAN),
      stop: accept(T.BOOLEAN),
    },
    outputs: {
      live_metrics: emit(T.METRICS),
      trajectory: emit(T.TRAJECTORY),
      trial_report: emit(T.TRIAL_REPORT),
    },
  },
  stanleyController: {
    inputs: {},
    outputs: { controller: emit(T.CONTROLLER_COMMAND), code: emit(T.ANY) },
  },
  // Verified from RosTopicViewerNode.jsx. This handle configures the topic name,
  // rather than transporting the ROS message's payload.
  rosTopicViewer: { inputs: { topic: accept(T.STRING) }, outputs: {} },
});

export function normalizeDataType(type) {
  if (typeof type !== "string") return null;
  const trimmed = type.trim();
  if (!trimmed) return null;
  // ROSLIB commonly uses package/Message while ROS 2 uses package/msg/Message.
  const rosMatch = trimmed.match(/^([a-zA-Z][\w]*)\/(?:msg\/)?([A-Za-z]\w*)$/);
  if (rosMatch) return `${rosMatch[1]}/msg/${rosMatch[2]}`;
  const aliases = { bool: T.BOOLEAN, float: T.NUMBER, int: T.NUMBER, text: T.STRING };
  return aliases[trimmed.toLowerCase()] || trimmed;
}

export function getPortContract(node, direction, handleId) {
  if (!node || !handleId) return null;
  const category = direction === "source" ? "outputs" : "inputs";
  // Future/custom nodes may opt into explicit per-node contracts.
  const dynamic = node.data?.validationPorts?.[category]?.[handleId];
  return dynamic || BLOCK_TYPE_REGISTRY[node.type]?.[category]?.[handleId] || null;
}

export function describePortType(contract, direction) {
  if (!contract) return null;
  const declared = direction === "source" ? contract.emits : contract.accepts;
  if (!declared) return null;
  return (Array.isArray(declared) ? declared : [declared])
    .map(normalizeDataType)
    .filter(Boolean);
}
