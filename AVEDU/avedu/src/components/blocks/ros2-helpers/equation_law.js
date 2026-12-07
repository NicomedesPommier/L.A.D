// =============================================================================
// equation_law.js
// Generator for the `equationLaw` RosFlow node ("Equation Law").
//
// A general control-law block: the student picks INPUT SOURCES (topics), types
// the law as math (equation_math.js), and routes named results to OUTPUT
// topics. One block → one ROS node, so it drops into the modular driving stack
// in place of any stage:
//
//   steering law     /tracking            → steer   → /steer_cmd  (replaces Steering Controller)
//   speed reference  /tracking            → v_ref   → /speed_ref  (replaces Speed Reference)
//   speed controller /speed_ref + /odom   → speed   → /speed_cmd  (replaces Speed Controller)
//   lidar reactive   /scan sectors        → steer, speed          (+ Vehicle Interface)
//   free             any Float32/Bool/JSON topics → any Float32/Bool/Twist
//
// The node runs the law at `rate_hz` (so integral/deriv see a steady dt), and:
//   - every unknown name in the law is a LIVE ROS parameter (Params widget);
//   - a required input older than `timeout` (or never received) → outputs go
//     to their safe values and the memory (integrals, filters) resets;
//   - a math error (÷0, sqrt(−1), result inf/NaN) → safe values for that tick,
//     logged with the line number;
//   - every output is clamped to its [min, max];
//   - all variables are published as JSON on /<node_name>/debug for plots.
// =============================================================================

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";
import {
  analyzeProgram, toPython, pyName, FUNCTIONS, CONSTANTS,
} from "./equation_math";

// ── Input sources ───────────────────────────────────────────────────────────
// Route Tracker /tracking JSON → variables (name, Python expression on `tr`, doc).
const TRACKING_VARS = [
  ["cte",            "_num(tr.get('cte'))",                            "lateral offset from the path, m (+ = car LEFT)"],
  ["cte_front",      "_num(tr.get('cte_front'))",                      "same, at the front axle (Stanley), m"],
  ["heading_error",  "_num(tr.get('heading_error'))",                  "path heading − car heading, rad (+ = path turns left)"],
  ["curvature",      "_num(tr.get('curvature'))",                      "path curvature, 1/m (+ = left turn)"],
  ["v",              "_num(tr.get('v'))",                              "car speed, m/s"],
  ["s",              "_num(tr.get('s'))",                              "distance travelled along the path, m"],
  ["remaining",      "_num(tr.get('remaining'))",                      "distance left to the goal, m"],
  ["lookahead_x",    "_num(_json_get(tr, 'lookahead.x_car'))",         "lookahead point ahead of the car, m (car frame)"],
  ["lookahead_y",    "_num(_json_get(tr, 'lookahead.y_car'))",         "lookahead point to the left, m (car frame)"],
  ["lookahead_dist", "_num(_json_get(tr, 'lookahead.distance'), 1.0)", "distance to the lookahead point, m"],
  ["speed_limit",    "_num(tr.get('speed_limit'), math.inf)",          "map speed limit, m/s (inf if none)"],
  ["stop_dist",      "_num(_json_get(tr, 'stop.distance'), math.inf)", "distance to the next stop line, m (inf if none)"],
  ["direction",      "_num(tr.get('direction'), 1.0)",                 "+1 forward / −1 reverse"],
  ["goal_reached",   "(1.0 if tr.get('goal_reached') else 0.0)",       "1 at the goal, else 0"],
];

const ODOM_VARS = [
  ["x",   "position x, m (map)"],
  ["y",   "position y, m (map)"],
  ["yaw", "heading, rad"],
  ["v",   "forward speed, m/s (from pose differences)"],
  ["w",   "yaw rate, rad/s (from pose differences)"],
];

export const INPUT_KINDS = {
  tracking: { label: "Route Tracker (/tracking)", topic: "/tracking", prefix: "",      required: true },
  odom:     { label: "Odometry",                  topic: "/odom",     prefix: "odom_", required: true },
  scan:     { label: "LIDAR sectors (/scan)",     topic: "/scan",     prefix: "",      required: true },
  float:    { label: "Number (Float32)",          topic: "/my_input", prefix: "",      required: true },
  bool:     { label: "Flag (Bool → 0/1)",         topic: "/stop",     prefix: "",      required: false },
  json:     { label: "JSON fields (String)",      topic: "/lane_obs", prefix: "",      required: true },
};

export const OUTPUT_TYPES = ["Float32", "Bool", "Twist.linear.x", "Twist.angular.z"];
export const SCAN_REDUCERS = ["min", "mean", "max"];

let _uid = 0;
export const newId = (p = "s") => `${p}${Date.now().toString(36)}${(_uid++).toString(36)}`;

export function newSource(kind) {
  const k = INPUT_KINDS[kind] ? kind : "float";
  const base = { id: newId("in"), kind: k, topic: INPUT_KINDS[k].topic, prefix: INPUT_KINDS[k].prefix, required: INPUT_KINDS[k].required };
  if (k === "float") return { ...base, name: "x" };
  if (k === "bool") return { ...base, name: "stop" };
  if (k === "json") return { ...base, fields: "offset, heading" };
  if (k === "scan") return { ...base, sectors: [{ name: "front", from: -15, to: 15, reduce: "min" }] };
  return base;
}

const jsonVar = (prefix, path) => `${prefix || ""}${String(path).trim().replace(/\./g, "_")}`;
const jsonFields = (src) => String(src.fields || "").split(",").map((f) => f.trim()).filter(Boolean);

/** Variables a source provides: [{ name, doc }]. */
export function sourceVariables(src) {
  const p = src.prefix || "";
  switch (src.kind) {
    case "tracking": return TRACKING_VARS.map(([n, , doc]) => ({ name: p + n, doc }));
    case "odom":     return ODOM_VARS.map(([n, doc]) => ({ name: p + n, doc }));
    case "scan":     return (src.sectors || []).map((s) => ({
      name: p + s.name, doc: `${s.reduce || "min"} range in ${s.from}°…${s.to}°, m (0° = ahead, + = left)`,
    }));
    case "float":    return [{ name: src.name, doc: `${src.topic} (Float32)` }];
    case "bool":     return [{ name: src.name, doc: `${src.topic} (Bool → 1/0)` }];
    case "json":     return jsonFields(src).map((f) => ({ name: jsonVar(p, f), doc: `${src.topic} → ${f}` }));
    default:         return [];
  }
}

// ── Presets ─────────────────────────────────────────────────────────────────
// Each is a full starting point: sources, law, outputs, parameter sliders and
// the preview axes. They reproduce what the fixed driving-stack blocks do, so
// a student can start from a law that already drives and change it.
const P = (value, min, max) => ({ value, min, max });

export const EQUATION_PRESETS = {
  steering: {
    label: "Steering law (/tracking → /steer_cmd)",
    nodeName: "steering_law",
    inputs: [{ kind: "tracking" }],
    equations: [
      "# Steering law = feed-forward (the curve ahead) + feedback (the errors)",
      "# cte > 0: car LEFT of the path · heading_error > 0: path turns left",
      "ff    = kff * atan(L * curvature)",
      "fb    = kh * heading_error - (kp * cte + kd * deriv(cte))",
      "steer = direction * (ff + fb)",
    ].join("\n"),
    outputs: [{ name: "steer", type: "Float32", topic: "/steer_cmd", min: -0.5, max: 0.5, safe: 0 }],
    params: { kff: P(1, 0, 2), L: P(0.26, 0.1, 0.5), kh: P(1, 0, 3), kp: P(2, 0, 6), kd: P(0.3, 0, 2) },
    preview: { x: "cte", lo: -0.3, hi: 0.3, y: "steer" },
    testValues: { v: 0.4, direction: 1, lookahead_dist: 0.5, remaining: 5 },
  },
  speedReference: {
    label: "Speed reference (/tracking → /speed_ref)",
    nodeName: "speed_ref_law",
    inputs: [{ kind: "tracking" }],
    equations: [
      "# How fast to go: cruise, slow down for curves (a = v²·κ), stop at the goal",
      "v_curve = sqrt(a_lat / max(abs(curvature), 0.01))",
      "v_goal  = sqrt(2 * a_brake * max(remaining - 0.05, 0))",
      "v_ref   = direction * min(v_cruise, v_curve, v_goal, speed_limit)",
    ].join("\n"),
    outputs: [{ name: "v_ref", type: "Float32", topic: "/speed_ref", min: -0.5, max: 1.5, safe: 0 }],
    params: { a_lat: P(0.6, 0.1, 2), a_brake: P(0.5, 0.1, 2), v_cruise: P(0.4, 0, 1.5) },
    preview: { x: "curvature", lo: -3, hi: 3, y: "v_ref" },
    testValues: { v: 0.4, direction: 1, remaining: 5, speed_limit: 10, stop_dist: 10, lookahead_dist: 0.5 },
  },
  speedController: {
    label: "Speed controller (/speed_ref + /odom → /speed_cmd)",
    nodeName: "speed_law",
    inputs: [{ kind: "float", topic: "/speed_ref", name: "ref" }, { kind: "odom" }],
    equations: [
      "# Track the speed reference: feed-forward (ref) + PI feedback on the error",
      "e     = ref - odom_v",
      "speed = kff * ref + kp * e + ki * integral(e, 1.0)",
      "speed = rate_limit(speed, max_accel)",
    ].join("\n"),
    outputs: [{ name: "speed", type: "Float32", topic: "/speed_cmd", min: -1, max: 1, safe: 0 }],
    params: { kff: P(1, 0, 2), kp: P(0.4, 0, 2), ki: P(0.3, 0, 2), max_accel: P(0.8, 0.1, 3) },
    preview: { x: "odom_v", lo: 0, hi: 1, y: "speed" },
    testValues: { ref: 0.4 },
  },
  lidar: {
    label: "LIDAR reactive (/scan → /steer_cmd + /speed_cmd)",
    nodeName: "lidar_law",
    inputs: [{
      kind: "scan",
      sectors: [
        { name: "front", from: -15, to: 15, reduce: "min" },
        { name: "right", from: -100, to: -80, reduce: "min" },
        { name: "left", from: 80, to: 100, reduce: "min" },
      ],
    }],
    equations: [
      "# No map: keep d_wall from the right wall, slow down and stop before obstacles",
      "# (a sector with no return reads the lidar's max range → cap it, or no wall = hard turn)",
      "e     = d_wall - min(right, 2 * d_wall)",
      "steer = kp * e + kd * deriv(e)",
      "speed = v_max * clamp((front - d_stop) / d_slow, 0, 1)",
    ].join("\n"),
    outputs: [
      { name: "steer", type: "Float32", topic: "/steer_cmd", min: -0.5, max: 0.5, safe: 0 },
      { name: "speed", type: "Float32", topic: "/speed_cmd", min: 0, max: 0.6, safe: 0 },
    ],
    params: { d_wall: P(0.4, 0.1, 1.5), kp: P(1.5, 0, 5), kd: P(0.2, 0, 2), v_max: P(0.3, 0, 1), d_stop: P(0.3, 0, 1), d_slow: P(0.5, 0.1, 2) },
    preview: { x: "right", lo: 0, hi: 1.5, y: "steer" },
    testValues: { front: 2, left: 1 },
  },
  free: {
    label: "Free (any topics)",
    nodeName: "my_law",
    inputs: [{ kind: "float", topic: "/my_input", name: "x" }],
    equations: "# Write your law. Unknown names become parameters (sliders).\ny = k * x",
    outputs: [{ name: "y", type: "Float32", topic: "/my_output", min: "", max: "", safe: 0 }],
    params: { k: P(1, 0, 2) },
    preview: { x: "x", lo: -1, hi: 1, y: "y" },
    testValues: {},
  },
};

/** Full block data for a preset (new ids, sources completed with defaults). */
export function presetData(key) {
  const pr = EQUATION_PRESETS[key] || EQUATION_PRESETS.steering;
  return {
    preset: EQUATION_PRESETS[key] ? key : "steering",
    nodeName: pr.nodeName,
    rateHz: 20,
    timeout: 0.5,
    inputs: pr.inputs.map((s) => ({ ...newSource(s.kind), ...s })),
    equations: pr.equations,
    outputs: pr.outputs.map((o) => ({ id: newId("out"), ...o })),
    params: JSON.parse(JSON.stringify(pr.params)),
    preview: { ...pr.preview },
    testValues: { ...pr.testValues },
  };
}

export const DEFAULT_PARAM = { value: 1, min: 0, max: 2 };

// ── Checking ────────────────────────────────────────────────────────────────
const IDENT = /^[A-Za-z][A-Za-z0-9_]*$/;
const isBlank = (v) => v === "" || v === null || v === undefined || !Number.isFinite(parseFloat(v));

/**
 * Everything the UI and the generator need to know about a block's data.
 * @returns {{ errors: string[], warnings: string[], analysis, inputVars }}
 *   errors are plain strings; equation errors are prefixed "line N:".
 */
export function checkEquationLaw(d) {
  const errors = [];
  const warnings = [];
  const inputs = Array.isArray(d?.inputs) ? d.inputs : [];
  const outputs = Array.isArray(d?.outputs) ? d.outputs : [];

  if (!IDENT.test(String(d?.nodeName || ""))) errors.push("Node name: letters, digits and _ only, starting with a letter");
  if (inputs.length === 0) errors.push("Add at least one input source");
  if (outputs.length === 0) errors.push("Add at least one output");

  // Input variables: valid, unique, not built-in names.
  const inputVars = [];
  const seen = new Map();
  inputs.forEach((src, i) => {
    if (!String(src.topic || "").trim()) errors.push(`Input ${i + 1}: topic is empty`);
    if (src.kind === "scan" && !(src.sectors || []).length) errors.push(`Input ${i + 1}: add at least one LIDAR sector`);
    for (const v of sourceVariables(src)) {
      if (!IDENT.test(String(v.name || ""))) {
        errors.push(`Input ${i + 1}: '${v.name || "(empty)"}' isn't a valid variable name`);
      } else if (v.name in CONSTANTS || v.name in FUNCTIONS || ["and", "or", "not"].includes(v.name)) {
        errors.push(`Input ${i + 1}: '${v.name}' is a built-in name — rename it (or set a prefix)`);
      } else if (seen.has(v.name)) {
        errors.push(`Inputs ${seen.get(v.name) + 1} and ${i + 1} both provide '${v.name}' — set a prefix on one`);
      } else {
        seen.set(v.name, i);
        inputVars.push({ ...v, source: i });
      }
    }
  });

  const analysis = analyzeProgram(d?.equations || "", inputVars.map((v) => v.name));
  analysis.errors.forEach((e) => errors.push(`line ${e.line}: ${e.msg}`));
  analysis.warnings.forEach((w) => warnings.push(w.msg));
  if (analysis.statements.length === 0 && analysis.errors.length === 0) errors.push("The law is empty — write at least one line like  y = k * x");

  // Outputs: assigned, valid topic, no Twist field written twice.
  const twistFields = new Map();
  outputs.forEach((o, i) => {
    if (!analysis.locals.includes(o.name)) errors.push(`Output ${i + 1}: '${o.name || "(none)"}' is never set by the law`);
    if (!String(o.topic || "").trim()) errors.push(`Output ${i + 1}: topic is empty`);
    if (!OUTPUT_TYPES.includes(o.type)) errors.push(`Output ${i + 1}: unknown type '${o.type}'`);
    if (String(o.type).startsWith("Twist")) {
      const key = `${o.topic}|${o.type}`;
      if (twistFields.has(key)) errors.push(`Outputs ${twistFields.get(key) + 1} and ${i + 1} both write ${o.type} on ${o.topic}`);
      twistFields.set(key, i);
      if (d?.isQCarMode && /cmd_vel$/.test(String(o.topic))) {
        warnings.push("On the real QCar /cmd_vel doesn't move the motors — send steer and speed to the Vehicle Interface (/steer_cmd, /speed_cmd) instead");
      }
    }
    if (!isBlank(o.min) && !isBlank(o.max) && parseFloat(o.min) > parseFloat(o.max)) {
      errors.push(`Output ${i + 1}: min is larger than max`);
    }
  });
  const topicTypes = new Map();
  outputs.forEach((o) => {
    const kind = String(o.type).startsWith("Twist") ? "Twist" : o.type;
    if (topicTypes.has(o.topic) && topicTypes.get(o.topic) !== kind) {
      errors.push(`${o.topic} is used for two different message types`);
    }
    topicTypes.set(o.topic, kind);
  });

  return { errors, warnings, analysis, inputVars };
}

// ── Code generation ─────────────────────────────────────────────────────────
const pyStr = (s) => `'${String(s).replace(/\\/g, "\\\\").replace(/'/g, "\\'")}'`;
const num = (v, def) => (Number.isFinite(parseFloat(v)) ? parseFloat(v) : def);

function sourceCallback(src, i, topic) {
  const p = src.prefix || "";
  const k = (name) => pyStr(name);
  const head = `    def _on_input_${i}(self, msg):   # ${topic} (${INPUT_KINDS[src.kind]?.label || src.kind})`;
  switch (src.kind) {
    case "tracking":
      return `${head}
        try:
            tr = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(tr, dict):
            return
        I = self._in
${TRACKING_VARS.map(([n, expr]) => `        I[${k(p + n)}] = ${expr}`).join("\n")}
        self._stamp[${i}] = time.monotonic()
`;
    case "odom":
      return `${head}
        # The browser sim publishes /odom with zero twist → speeds from pose differences.
        pos, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        now = time.monotonic()
        I = self._in
        last = self._odom_last.get(${i})
        if last is not None:
            x0, y0, yaw0, t0 = last
            dt = now - t0
            if dt > 1e-3:
                v = ((pos.x - x0) * math.cos(yaw) + (pos.y - y0) * math.sin(yaw)) / dt
                w = _wrap(yaw - yaw0) / dt
                I[${k(p + "v")}] = 0.7 * I[${k(p + "v")}] + 0.3 * v
                I[${k(p + "w")}] = 0.7 * I[${k(p + "w")}] + 0.3 * w
        self._odom_last[${i}] = (pos.x, pos.y, yaw, now)
        I[${k(p + "x")}], I[${k(p + "y")}], I[${k(p + "yaw")}] = pos.x, pos.y, yaw
        self._stamp[${i}] = now
`;
    case "scan":
      return `${head}
        sectors = self._sectors[${i}]
        vals = [[] for _ in sectors]
        for j, r in enumerate(msg.ranges):
            if not (math.isfinite(r) and msg.range_min <= r <= msg.range_max):
                continue
            a = _wrap(msg.angle_min + j * msg.angle_increment)
            for n, (_key, lo, hi, _red) in enumerate(sectors):
                if (lo <= a <= hi) if lo <= hi else (a >= lo or a <= hi):
                    vals[n].append(r)
        for (key, _lo, _hi, red), vs in zip(sectors, vals):
            if not vs:
                self._in[key] = float(msg.range_max)     # nothing in range
            elif red == 'mean':
                self._in[key] = sum(vs) / len(vs)
            elif red == 'max':
                self._in[key] = max(vs)
            else:
                self._in[key] = min(vs)
        self._stamp[${i}] = time.monotonic()
`;
    case "float":
      return `${head}
        self._in[${k(src.name)}] = float(msg.data)
        self._stamp[${i}] = time.monotonic()
`;
    case "bool":
      return `${head}
        self._in[${k(src.name)}] = 1.0 if msg.data else 0.0
        self._stamp[${i}] = time.monotonic()
`;
    case "json":
      return `${head}
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        I = self._in
${jsonFields(src).map((f) => `        I[${k(jsonVar(p, f))}] = _num(_json_get(d, ${pyStr(f)}))`).join("\n")}
        self._stamp[${i}] = time.monotonic()
`;
    default:
      return "";
  }
}

const MSG_FOR_KIND = { tracking: "String", odom: "Odometry", scan: "LaserScan", float: "Float32", bool: "Bool", json: "String" };

function clampPy(expr, o) {
  const lo = isBlank(o.min) ? null : pyFloat(o.min);
  const hi = isBlank(o.max) ? null : pyFloat(o.max);
  if (lo !== null && hi !== null) return `_clamp(${expr}, ${lo}, ${hi})`;
  if (lo !== null) return `max(${lo}, ${expr})`;
  if (hi !== null) return `min(${hi}, ${expr})`;
  return expr;
}

function errorFile(errors) {
  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 Equation Law — this block has errors, so no node was generated yet:
${errors.map((e) => `#   • ${e}`).join("\n")}
# Fix them in the block and this file will update.
# =============================================================================

raise SystemExit("Equation Law block has errors — see the top of this file")
`;
}

export function generateEquationLawCode(d) {
  if (!d) return "";
  const { errors, analysis } = checkEquationLaw(d);
  if (errors.length) return errorFile(errors);

  const nodeName = d.nodeName;
  const className = pascalCase(nodeName);
  const ctx = { canvasId: d.canvasId, isQCarMode: d?.isQCarMode || false };
  const ns = (topic) => enforceWorkspace(String(topic).trim(), ctx);
  const rate = Math.max(1, num(d.rateHz, 20));
  const timeout = Math.max(0.05, num(d.timeout, 0.5));
  const inputs = d.inputs;
  const outputs = d.outputs;
  const params = analysis.params.map((name) => {
    const cfg = { ...DEFAULT_PARAM, ...(d.params?.[name] || {}) };
    return { name, value: num(cfg.value, 1) };
  });

  const kinds = new Set(inputs.map((s) => s.kind));
  const outTypes = new Set(outputs.map((o) => (String(o.type).startsWith("Twist") ? "Twist" : o.type)));
  const stdMsgs = new Set(["String"]);                    // String: /debug
  if (kinds.has("float") || outTypes.has("Float32")) stdMsgs.add("Float32");
  if (kinds.has("bool") || outTypes.has("Bool")) stdMsgs.add("Bool");

  // Initial value of every input variable (until its first message).
  const initValue = (src, varName) => {
    if (src.kind === "scan") return "math.inf";                 // nothing seen yet = far
    const base = varName.slice((src.prefix || "").length);
    if (src.kind === "tracking" && (base === "speed_limit" || base === "stop_dist")) return "math.inf";
    if (src.kind === "tracking" && base === "direction") return "1.0";
    return "0.0";
  };
  const initIn = inputs.flatMap((src) =>
    sourceVariables(src).map((v) => `${pyStr(v.name)}: ${initValue(src, v.name)}`));

  const sectorsInit = inputs.map((src, i) => src.kind !== "scan" ? null :
    `            ${i}: [${(src.sectors || []).map((s) =>
      `(${pyStr((src.prefix || "") + s.name)}, math.radians(${pyFloat(s.from)}), math.radians(${pyFloat(s.to)}), ${pyStr(SCAN_REDUCERS.includes(s.reduce) ? s.reduce : "min")})`).join(", ")}],`
  ).filter(Boolean);

  const required = inputs.map((s, i) => (s.required === false ? null : i)).filter((i) => i !== null);

  // Publishers: one per Float32/Bool output, one per Twist topic.
  const twistTopics = [...new Set(outputs.filter((o) => o.type.startsWith("Twist")).map((o) => o.topic.trim()))];
  const pubInit = [
    ...outputs.map((o, j) => o.type.startsWith("Twist") ? null :
      `        self._pub_${j} = self.create_publisher(${o.type}, ${pyStr(ns(o.topic))}, 10)`).filter(Boolean),
    ...twistTopics.map((t, j) => `        self._pub_twist_${j} = self.create_publisher(Twist, ${pyStr(ns(t))}, 10)`),
  ];
  const publishLines = [
    ...outputs.map((o, j) => o.type === "Float32"
      ? `        self._pub_${j}.publish(Float32(data=float(vals[${pyStr(o.name)}])))`
      : o.type === "Bool"
        ? `        self._pub_${j}.publish(Bool(data=bool(vals[${pyStr(o.name)}] != 0.0)))`
        : null).filter(Boolean),
    ...twistTopics.map((t, j) => {
      const lin = outputs.find((o) => o.topic.trim() === t && o.type === "Twist.linear.x");
      const ang = outputs.find((o) => o.topic.trim() === t && o.type === "Twist.angular.z");
      return [
        `        tw = Twist()`,
        lin ? `        tw.linear.x = float(vals[${pyStr(lin.name)}])` : null,
        ang ? `        tw.angular.z = float(vals[${pyStr(ang.name)}])` : null,
        `        self._pub_twist_${j}.publish(tw)`,
      ].filter(Boolean).join("\n");
    }),
  ];

  const safeDict = `{${outputs.map((o) => `${pyStr(o.name)}: ${pyFloat(num(o.safe, 0))}`).join(", ")}}`;
  const clampDict = outputs.map((o) =>
    `            ${pyStr(o.name)}: ${clampPy(`float(out[${pyStr(o.name)}])`, o)},`).join("\n");

  // The law itself.
  const lawLines = [
    "        I, P = self._in, self._p",
    ...analysis.inputsUsed.map((n) => `        ${pyName(n)} = I[${pyStr(n)}]`),
    ...analysis.params.map((n) => `        ${pyName(n)} = P[${pyStr(n)}]`),
    ...analysis.statements.map((s) => `        self._ln = ${s.line}\n        ${pyName(s.name)} = ${toPython(s.expr)}`),
    `        out = {${outputs.map((o) => `${pyStr(o.name)}: ${pyName(o.name)}`).join(", ")}}`,
    `        dbg = {${analysis.locals.map((n) => `${pyStr(n)}: ${pyName(n)}`).join(", ")}}`,
    "        return out, dbg",
  ];

  const usedStateful = new Set();
  analysis.statements.forEach((s) => {
    const visit = (n) => {
      if (n.t === "call") { if (FUNCTIONS[n.name]?.stateful) usedStateful.add(n.name); n.args.forEach(visit); }
      else if (n.t === "un") visit(n.a);
      else if (n.t === "bin") { visit(n.a); visit(n.b); }
    };
    visit(s.expr);
  });

  const STATEFUL_PY = {
    integral: `    def _integral(self, i, x, limit=None):
        s = self._st.get(i, 0.0) + x * self._dt
        if limit is not None:
            s = _clamp(s, -abs(limit), abs(limit))      # anti-windup
        self._st[i] = s
        return s
`,
    deriv: `    def _deriv(self, i, x):
        prev = self._st.get(i)
        self._st[i] = x
        return 0.0 if prev is None else (x - prev) / self._dt
`,
    lowpass: `    def _lowpass(self, i, x, tau):
        prev = self._st.get(i)
        y = x if prev is None else prev + self._dt / (max(tau, 0.0) + self._dt) * (x - prev)
        self._st[i] = y
        return y
`,
    prev: `    def _prev(self, i, x):
        prev = self._st.get(i, x)
        self._st[i] = x
        return prev
`,
    rate_limit: `    def _rate_limit(self, i, x, r):
        prev = self._st.get(i, 0.0)
        step = abs(r) * self._dt
        y = prev + _clamp(x - prev, -step, step)
        self._st[i] = y
        return y
`,
  };

  const lawComment = String(d.equations || "").split(/\r?\n/).map((l) => `#   ${l}`).join("\n");
  const inputsComment = inputs.map((s) =>
    `#   ${ns(s.topic)}  →  ${sourceVariables(s).map((v) => v.name).join(", ")}${s.required === false ? "   (optional)" : ""}`).join("\n");
  const outputsComment = outputs.map((o) => {
    const lim = [isBlank(o.min) ? "−∞" : o.min, isBlank(o.max) ? "∞" : o.max];
    return `#   ${o.name}  →  ${ns(o.topic)} (${o.type}, [${lim[0]}, ${lim[1]}], safe ${num(o.safe, 0)})`;
  }).join("\n");

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Equation Law — ${nodeName}   (${rate} Hz)
# Law:
${lawComment}
# Inputs:
${inputsComment}
# Outputs:
${outputsComment}
# Parameters (live — ros2 param set / Params widget): ${params.map((p) => p.name).join(", ") || "none"}
# A required input older than timeout → safe outputs + memory reset.
# All variables: ${ns(`/${nodeName}/debug`)} (JSON)
# =============================================================================

import json
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
${LIVE_PARAMS_IMPORT_PY}
from std_msgs.msg import ${[...stdMsgs].sort().join(", ")}${kinds.has("odom") ? "\nfrom nav_msgs.msg import Odometry" : ""}${kinds.has("scan") ? "\nfrom sensor_msgs.msg import LaserScan" : ""}${outTypes.has("Twist") ? "\nfrom geometry_msgs.msg import Twist" : ""}


${LIVE_PARAMS_HELPER_PY}


def _num(x, default=0.0):
    """Number from a message field; default for missing / null / NaN."""
    try:
        v = float(x)
    except (TypeError, ValueError):
        return default
    return default if v != v else v


def _json_get(d, path):
    for key in path.split('.'):
        if not isinstance(d, dict):
            return None
        d = d.get(key)
    return d


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


def _sign(x):
    return 1.0 if x > 0 else (-1.0 if x < 0 else 0.0)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _deadzone(x, w):
    w = abs(w)
    return 0.0 if abs(x) <= w else x - math.copysign(w, x)


def _pow(a, b):
    return math.pow(a, b)     # raises on (−8)^(1/3) instead of returning a complex number


def _jsonable(v):
    v = float(v)
    return v if math.isfinite(v) else str(v)


class ${className}(Node):
    def __init__(self):
        super().__init__(${pyStr(nodeName)})

        self.declare_parameter('rate_hz', ${pyFloat(rate)})
        self.declare_parameter('timeout', ${pyFloat(timeout)})       # s, required input older → safe outputs
${params.map((p) => `        self.declare_parameter(${pyStr(p.name)}, ${pyFloat(p.value)})`).join("\n") || "        # (the law has no parameters)"}

        gp = lambda n: self.get_parameter(n).value
        self._timeout = float(gp('timeout'))
        self._p = {n: float(gp(n)) for n in (${params.map((p) => pyStr(p.name)).join(", ")}${params.length === 1 ? "," : ""})}
        self._in = {${initIn.join(", ")}}
        self._stamp = [None] * ${inputs.length}
        self._odom_last = {}
        self._sectors = {
${sectorsInit.join("\n")}
        }
        self._st = {}                 # memory of integral / deriv / lowpass / prev / rate_limit
        self._dt = 1.0 / float(gp('rate_hz'))
        self._t0 = self._last = time.monotonic()
        self._ln = 0
        self._err_t = 0.0
        self._status = ''

${inputs.map((s, i) => `        self.create_subscription(${MSG_FOR_KIND[s.kind]}, ${pyStr(ns(s.topic))}, self._on_input_${i}, 10)`).join("\n")}
${pubInit.join("\n")}
        self._pub_debug = self.create_publisher(String, ${pyStr(ns(`/${nodeName}/debug`))}, 10)
        self.create_timer(1.0 / float(gp('rate_hz')), self._tick)

${liveParamsInitPy({
    ...Object.fromEntries(params.map((p) => [p.name, [`lambda v: self._p.__setitem__(${pyStr(p.name)}, v)`, "float"]])),
    timeout: ["'_timeout'", "float"],
  })}
        self.get_logger().info('Equation law ready — outputs: ${outputs.map((o) => `${o.name} → ${ns(o.topic)}`).join(", ")}')

    # ── inputs ────────────────────────────────────────────────────────────────
${inputs.map((s, i) => sourceCallback(s, i, ns(s.topic))).join("\n")}
    # ── memory helpers ───────────────────────────────────────────────────────
${[...usedStateful].map((n) => STATEFUL_PY[n]).join("\n") || "    pass\n"}
    # ── the law (from the block's equations) ─────────────────────────────────
    def _law(self, dt, t):
${lawLines.join("\n")}

    # ── tick: check inputs, run the law, clamp, publish ──────────────────────
    def _tick(self):
        now = time.monotonic()
        dt = min(1.0, max(1e-3, now - self._last))
        self._last, self._dt = now, dt
        stale = [topic for i, topic in ((${required.map((i) => `(${i}, ${pyStr(ns(inputs[i].topic))})`).join(", ")}${required.length === 1 ? "," : ""}))
                 if self._stamp[i] is None or now - self._stamp[i] > self._timeout]
        if stale:
            self._st.clear()          # don't integrate while waiting
            self._publish(${safeDict}, {}, 'waiting for ' + ', '.join(stale))
            return
        try:
            out, dbg = self._law(dt, now - self._t0)
            for name, value in out.items():
                if not math.isfinite(float(value)):
                    raise ValueError(f'{name} = {value}')
        except (ArithmeticError, ValueError, TypeError) as e:
            if now - self._err_t > 2.0:
                self._err_t = now
                self.get_logger().warn(f'law line {self._ln}: {e} → safe outputs')
            self._publish(${safeDict}, {}, f'error on line {self._ln}: {e}')
            return
        vals = {
${clampDict}
        }
        self._publish(vals, dbg, 'ok')

    def _publish(self, vals, dbg, status):
${publishLines.join("\n")}
        if status != self._status:
            self._status = status
            self.get_logger().info(f'status: {status}')
        self._pub_debug.publish(String(data=json.dumps({
            'status': status,
            'outputs': {k: _jsonable(v) for k, v in vals.items()},
            'vars': {k: _jsonable(v) for k, v in dbg.items()},
            'params': dict(self._p),
        })))


def main(args=None):
    rclpy.init(args=args)
    node = ${className}()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C or SIGTERM (launch / docker stop)
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
