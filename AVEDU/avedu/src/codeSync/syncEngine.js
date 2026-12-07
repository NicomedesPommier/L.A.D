/**
 * L.A.D. Two-way Code Sync, v1.
 * Scope: a single generated ROS 2 Publisher, Subscriber, PID or Pure Pursuit
 * linked to a saved visual graph.
 * Parses only literal ROS parameter declarations in the generator's known template.
 * Not a general Python parser / AST. Unsupported edits remain in Python, not graph.
 */
export const SYNC_MARKER = "# LAD_BLOCK_SYNC_V1: ";

// Contract for supported source nodes and their exact Python parameter names.
// Never map fields absent from the visual block (e.g. Pure Pursuit max_angular).
// Defaults match the existing code generators, NOT arbitrary UI guesses.
const SPECS = {
  rosPublisher: {
    topicName: { param: "topic_name", kind: "topic", default: "/chatter" },
    queueSize: { param: "queue_size", kind: "positiveInt", default: "10" },
    frequency: { param: "publish_frequency", kind: "positive", default: "1" },
  },
  rosSubscriber: {
    topicName: { param: "topic_name", kind: "topic", default: "/chatter" },
    queueSize: { param: "queue_size", kind: "positiveInt", default: "10" },
  },
  pidController: {
    kp: { param: "kp", kind: "finite", default: "1" },
    ki: { param: "ki", kind: "finite", default: "0" },
    kd: { param: "kd", kind: "finite", default: "0" },
  },
  stanleyController: {
    odomTopic: { param: "odom_topic", kind: "topic", default: "/odom" },
    pathTopic: { param: "path_topic", kind: "topic", default: "/planned_path" },
    cmdVelTopic: { param: "cmd_vel_topic", kind: "topic", default: "/cmd_vel" },
    cruiseSpeed: { param: "cruise_speed", kind: "positive", default: "0.4" },
    stanleyGain: { param: "stanley_gain", kind: "nonnegative", default: "1.0" },
    softeningTerm: { param: "softening_term", kind: "positive", default: "0.1" },
    wheelbase: { param: "wheelbase", kind: "positive", default: "0.26" },
    maxSteering: { param: "max_steering", kind: "steering", default: "0.45" },
  },
  purePursuit: {
    odomTopic: { param: "odom_topic", kind: "topic", default: "/odom" },
    pathTopic: { param: "path_topic", kind: "topic", default: "/planned_path" },
    cmdVelTopic: { param: "cmd_vel_topic", kind: "topic", default: "/cmd_vel" },
    speed: { param: "speed", kind: "positive", default: "0.4" },
    lookahead: { param: "lookahead", kind: "positive", default: "0.6" },
    goalTolerance: { param: "goal_tolerance", kind: "positive", default: "0.25" },
  },
};
const FIELDS = Object.fromEntries(
  Object.entries(SPECS).map(([type, spec]) => [type, Object.keys(spec)])
);
const TOPIC_FIELDS = new Set(["topicName", "odomTopic", "pathTopic", "cmdVelTopic"]);
const ACCEPTED_GRAPH = /\.(canvas|blocks)$/i;
const PY_LITERAL = /(?:'(?:[^'\\\r\n]|\\.)*'|"(?:[^"\\\r\n]|\\.)*"|[+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)/;

function fail(message) { throw new Error(`[Two-way Sync] ${message}`); }
function isObject(value) { return !!value && typeof value === "object" && !Array.isArray(value); }
function own(obj, key) { return Object.prototype.hasOwnProperty.call(obj, key); }

function pythonString(raw) {
  const quoted = /^(['"])(.*)\1$/.exec(raw);
  if (!quoted) fail("Se esperaba un literal Python de texto.");
  const body = quoted[2];
  // Refuse escapes rather than evaluating arbitrary Python expressions.
  if (body.includes("\\")) fail("No se admiten escapes en el tópico dentro de la versión 1.");
  return body;
}

function normalizeTopic(value) {
  if (typeof value !== "string" || !/^\/?[a-zA-Z_][a-zA-Z_0-9]*(?:\/[a-zA-Z_][a-zA-Z_0-9]*)*$/.test(value)) {
    fail(`Nombre de tópico inválido: ${String(value)}`);
  }
  return value;
}

function normalizedField(key, value, sourceType) {
  const spec = SPECS[sourceType]?.[key];
  if (!spec) fail(`Campo no soportado: ${sourceType}.${key}`);
  if (spec.kind === "topic") return normalizeTopic(value);
  // Empty/null strings MUST NOT be interpreted as zero (Number("") === 0).
  if (value === null || value === undefined || String(value).trim() === "") {
    fail(`Valor ausente de ${key}`);
  }
  const n = Number(value);
  if (!Number.isFinite(n) ||
      (spec.kind === "positive" && n <= 0) ||
      (spec.kind === "nonnegative" && n < 0) ||
      (spec.kind === "steering" && (n <= 0 || n > 1.2)) ||
      (spec.kind === "positiveInt" && (!Number.isSafeInteger(n) || n <= 0))) {
    fail(`Valor inválido para ${key}: ${String(value)}`);
  }
  return String(n);
}

function same(key, a, b, sourceType) {
  return normalizedField(key, a, sourceType) === normalizedField(key, b, sourceType);
}

/** Resolved visual value, with generator-compatible defaults when unset. */
export function getSourceFieldValue(nodeData, sourceType, field) {
  const spec = SPECS[sourceType]?.[field];
  if (!spec) fail(`Campo no soportado: ${sourceType}.${field}`);
  return String(nodeData?.[field] ?? spec.default);
}

/** Read literal values from generated templates, refusing ambiguity. */
export function readRosParameters(source, sourceType) {
  if (!FIELDS[sourceType]) fail(`Tipo de bloque no soportado: ${sourceType}`);
  if (typeof source !== "string" || source.length > 400000) fail("Código Python ausente o demasiado grande.");
  const required = sourceType === "rosPublisher" || sourceType === "pidController" || sourceType === "purePursuit" || sourceType === "stanleyController"
    ? "create_publisher" : "create_subscription";
  if (!source.includes(`self.${required}(`)) {
    fail(`No aparece self.${required} en el código.`);
  }
  if (sourceType === "pidController" && !source.includes("self.create_timer(")) {
    fail("No aparece el timer de PID en el código.");
  }
  if (sourceType === "purePursuit" && (!source.includes("self.create_timer(") || !source.includes("self._control"))) {
    fail("No aparece el lazo de control de Pure Pursuit en el código.");
  }
  if (sourceType === "stanleyController" &&
      (!source.includes("self.create_timer(") || !source.includes("self._control") ||
       !source.includes("self.create_subscription("))) {
    fail("No aparece el lazo ROS 2 de Stanley en el código.");
  }
  const result = {};
  for (const key of FIELDS[sourceType]) {
    const literal = PY_LITERAL.source;
    // One declaration per recognized key, anchored at line start.
    const rx = new RegExp(`^\\s*self\\.declare_parameter\\s*\\(\\s*['\"]${SPECS[sourceType][key].param}['\"]\\s*,\\s*(${literal})\\s*\\)\\s*(?:#.*)?$`, "gm");
    const matched = [...source.matchAll(rx)];
    if (matched.length !== 1) fail(`Se esperaba una sola declaración literal de ${SPECS[sourceType][key].param} (encontradas: ${matched.length}).`);
    const value = TOPIC_FIELDS.has(key) ? pythonString(matched[0][1]) : matched[0][1];
    result[key] = normalizedField(key, value, sourceType);
  }
  return result;
}

function validateGraphPath(path) {
  if (typeof path !== "string" || !ACCEPTED_GRAPH.test(path) || path.startsWith("/") || path.includes("\\") || path.split("/").includes("..")) {
    fail("La ruta de origen debe ser un archivo .canvas o .blocks relativo al workspace.");
  }
  return path;
}

/** Only stamp when one supported source is wired directly to ConvertToCode. */
export function buildSourceMetadata(graph, toCodeId, graphPath, generatedCode) {
  validateGraphPath(graphPath);
  const incoming = (graph?.edges || []).filter((e) => e.target === toCodeId);
  if (incoming.length !== 1) return null;
  const src = (graph.nodes || []).find((n) => n.id === incoming[0].source);
  if (!src || !FIELDS[src.type]) return null;
  // Stanley has a benchmark candidate output and a separate code output.
  if (src.type === "stanleyController" && incoming[0].sourceHandle !== "code") return null;
  // A Publisher wired to another block's data input may emit keyboard teleop,
  // which isn't the normal publisher template.
  if (src.type === "rosPublisher" && (graph.edges || []).some((e) => e.target === src.id && e.targetHandle === "data")) return null;
  let emitted;
  try { emitted = readRosParameters(generatedCode, src.type); } catch { return null; }
  const original = {};
  for (const field of FIELDS[src.type]) {
    original[field] = getSourceFieldValue(src.data, src.type, field);
  }
  return {
    v: 1,
    graphPath,
    sourceNodeId: src.id,
    sourceType: src.type,
    toCodeNodeId: toCodeId,
    original,
    emitted,
  };
}

export function attachSourceMetadata(code, metadata) {
  if (!metadata) return code;
  if (typeof code !== "string") fail("Código generado no válido.");
  const cleared = code.replace(/^# LAD_BLOCK_SYNC_V1: .*\r?\n/gm, "");
  const marker = `${SYNC_MARKER}${JSON.stringify(metadata)}\n`;
  // Keep #! on first line so generated Python remains directly executable.
  if (cleared.startsWith("#!")) {
    const nl = cleared.indexOf("\n");
    if (nl >= 0) return `${cleared.slice(0, nl + 1)}${marker}${cleared.slice(nl + 1)}`;
  }
  return `${marker}${cleared}`;
}

/** Return null for ordinary Python without provenance. Throw for corrupt provenance. */
export function readSourceMetadata(code) {
  if (typeof code !== "string") return null;
  const lines = code.split(/\r?\n/).filter((l) => l.startsWith(SYNC_MARKER));
  if (lines.length === 0) return null;
  if (lines.length !== 1) fail("Se encontró más de una marca de sincronización.");
  let obj;
  try { obj = JSON.parse(lines[0].slice(SYNC_MARKER.length)); } catch { fail("La marca de sincronización está dañada."); }
  if (!isObject(obj) || obj.v !== 1 || !FIELDS[obj.sourceType] || typeof obj.sourceNodeId !== "string" || typeof obj.toCodeNodeId !== "string" || !isObject(obj.original) || !isObject(obj.emitted)) {
    fail("Metadatos de origen inválidos.");
  }
  validateGraphPath(obj.graphPath);
  for (const f of FIELDS[obj.sourceType]) {
    if (!own(obj.original, f) || !own(obj.emitted, f)) fail(`Falta ${f} en los metadatos.`);
  }
  return obj;
}

function demapTopic(emitted, edited, original) {
  const originalTopic = normalizeTopic(original);
  const generatedTopic = normalizeTopic(emitted);
  const newTopic = normalizeTopic(edited);
  // Generated topic may carry a workspace prefix from enforceWorkspace().
  const prefix = generatedTopic.endsWith(originalTopic)
    ? generatedTopic.slice(0, -originalTopic.length) : null;
  if (prefix === null) fail("No se pudo determinar el namespace generado de forma segura.");
  if (!prefix) return newTopic;
  if (!newTopic.startsWith(prefix)) fail(`No cambies el namespace del workspace (${prefix}) desde Python.`);
  const visible = newTopic.slice(prefix.length);
  return normalizeTopic(visible);
}

/** Pure mapping: no mutation, no async storage, and no rewriting Python. */
export function reconcilePythonToGraph(code, graph) {
  const meta = readSourceMetadata(code);
  if (!meta) return { status: "unlinked", graph, changes: [] };
  if (!Array.isArray(graph?.nodes) || !Array.isArray(graph?.edges)) fail("El archivo visual no contiene nodes y edges.");
  const node = graph.nodes.find((n) => n.id === meta.sourceNodeId);
  if (!node || node.type !== meta.sourceType) fail("El bloque de origen ya no existe o cambió de tipo.");
  const hasEdge = graph.edges.some((e) => e.source === node.id && e.target === meta.toCodeNodeId);
  if (!hasEdge) fail("Ya no existe la conexión original con ConvertToCode.");
  const parsed = readRosParameters(code, meta.sourceType);
  const changes = [];
  const updatedData = { ...node.data };
  for (const field of FIELDS[meta.sourceType]) {
    if (same(field, parsed[field], meta.emitted[field], meta.sourceType)) continue;
    if (!same(field, getSourceFieldValue(node.data, meta.sourceType, field), meta.original[field], meta.sourceType)) {
      fail(`Conflicto: ${field} también cambió en el grafo. No se sobrescribirá.`);
    }
    const handle = field === "topicName" ? "topic" : field === "frequency" ? "frequency" : null;
    if (handle && graph.edges.some((e) => e.target === node.id && e.targetHandle === handle)) {
      fail(`El parámetro ${field} está controlado por otro bloque conectado. Modifícalo en el grafo.`);
    }
    const value = TOPIC_FIELDS.has(field)
      ? demapTopic(meta.emitted[field], parsed[field], meta.original[field]) : parsed[field];
    if (!same(field, value, getSourceFieldValue(node.data, meta.sourceType, field), meta.sourceType)) {
      updatedData[field] = value;
      changes.push({ nodeId: node.id, field, value });
    }
  }
  if (!changes.length) return { status: "no_changes", graph, changes };
  const updatedGraph = {
    ...graph,
    nodes: graph.nodes.map((n) => n.id === node.id ? { ...n, data: updatedData } : n),
  };
  return { status: "updated", graph: updatedGraph, changes };
}

/**
 * After a successful reconciliation, advance the provenance baseline to the
 * new graph and Python literals. The header changes, user code does not.
 */
export function rebaseSourceMetadata(code, updatedGraph) {
  const old = readSourceMetadata(code);
  if (!old) return code;
  const src = (updatedGraph?.nodes || []).find((n) => n.id === old.sourceNodeId);
  if (!src || src.type !== old.sourceType) fail("No se puede actualizar la procedencia: bloque de origen ausente.");
  const next = {
    ...old,
    original: Object.fromEntries(FIELDS[old.sourceType].map((f) => [f, getSourceFieldValue(src.data, old.sourceType, f)])),
    emitted: readRosParameters(code, old.sourceType),
  };
  return code.split(/\r?\n/).map((line) =>
    line.startsWith(SYNC_MARKER) ? `${SYNC_MARKER}${JSON.stringify(next)}` : line
  ).join("\n");
}
