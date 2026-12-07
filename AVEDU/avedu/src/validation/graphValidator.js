import { BLOCK_TYPE_REGISTRY, normalizeDataType } from "./blockTypeRegistry";
import { checkAllConnections } from "./connectionValidator";
import { validateNamespaces } from "./namespaceValidator";

const reportIssue = (code, severity, message, details = {}) => ({
  code, severity, message, ...details,
});

function hasIncomingEdge(edges, nodeId, handleId) {
  return edges.some((edge) => edge.target === nodeId && edge.targetHandle === handleId);
}

// Compare ROS publishers/subscribers/viewers configured on the same literal
// topic. This does not claim runtime availability and does not expand a
// workspace namespace (that requires ROS runtime configuration).
export function validateLocalRosTopicTypes(nodes = []) {
  const errors = [];
  const topicGroups = new Map();
  for (const node of nodes) {
    if (!["rosPublisher", "rosSubscriber", "rosTopicViewer"].includes(node.type)) continue;
    const d = node.data || {};
    const topic = typeof d.topicName === "string" ? d.topicName.trim() : "";
    const type = d.msgPackage && d.msgType
      ? normalizeDataType(`${d.msgPackage}/${d.msgType}`) : null;
    if (!topic || !type) continue;
    if (!topicGroups.has(topic)) topicGroups.set(topic, []);
    topicGroups.get(topic).push({ nodeId: node.id, nodeType: node.type, type });
  }
  for (const [topic, endpoints] of topicGroups) {
    const types = [...new Set(endpoints.map((item) => item.type))];
    if (types.length < 2) continue;
    errors.push(reportIssue("ROS_TOPIC_TYPE_MISMATCH", "error",
      `El tópico '${topic}' tiene tipos ROS incompatibles: ${types.join(" vs ")}.`,
      { topic, nodeId: endpoints[0].nodeId,
        relatedNodeIds: endpoints.map((item) => item.nodeId),
        messageTypes: types }));
  }
  return { errors };
}

export function validateGraph(nodes = [], edges = []) {
  const { errors, warnings } = checkAllConnections(nodes, edges);
  errors.push(...validateLocalRosTopicTypes(nodes).errors);
  warnings.push(...validateNamespaces(nodes).warnings);

  for (const node of nodes) {
    const data = node.data || {};
    const contract = BLOCK_TYPE_REGISTRY[node.type];
    for (const [handleId, port] of Object.entries(contract?.inputs || {})) {
      if (port.required && !hasIncomingEdge(edges, node.id, handleId)) {
        warnings.push(reportIssue("REQUIRED_INPUT_UNCONNECTED", "warning",
          `La entrada '${handleId}' de ${node.type} no está conectada.`,
          { nodeId: node.id, handleId }));
      }
    }

    if (["rosPublisher", "rosSubscriber", "rosTopicViewer"].includes(node.type)) {
      const configured = typeof data.topicName === "string" && data.topicName.trim();
      if (!configured && !hasIncomingEdge(edges, node.id, "topic")) {
        errors.push(reportIssue("TOPIC_NAME_EMPTY", "error",
          `${node.type} necesita un nombre de tópico.`, { nodeId: node.id }));
      }
      const pkg = data.msgPackage;
      const msgType = data.msgType;
      if ((pkg && !msgType) || (!pkg && msgType)) {
        warnings.push(reportIssue("MESSAGE_TYPE_INCOMPLETE", "warning",
          `${node.type} tiene un tipo ROS incompleto (msgPackage/msgType).`, { nodeId: node.id }));
      }
    }

    if (node.type === "inBrowserMetricsRecorder") {
      const mode = data.dataSource || data.sourceMode || "demo";
      if (["live_ros2", "live_ros", "ros2"].includes(mode) &&
          !String(data.odomTopic || "").trim() &&
          !hasIncomingEdge(edges, node.id, "odom")) {
        errors.push(reportIssue("ODOMETRY_TOPIC_EMPTY", "error",
          "Metrics Recorder en modo ROS 2 necesita tópico de odometría o una entrada conectada.",
          { nodeId: node.id }));
      }
    }

    if (node.type === "controllerSlot" &&
        !hasIncomingEdge(edges, node.id, "controller_in") &&
        edges.some((edge) => edge.source === node.id)) {
      warnings.push(reportIssue("EMPTY_CONTROLLER_SLOT", "warning",
        "Controller Slot está conectado a otro bloque pero no tiene un controlador de entrada.",
        { nodeId: node.id }));
    }
  }
  return {
    valid: errors.length === 0,
    errors,
    warnings,
    statistics: {
      nodeCount: nodes.length,
      edgeCount: edges.length,
      errorCount: errors.length,
      warningCount: warnings.length,
    },
  };
}
