import { describePortType, getPortContract } from "./blockTypeRegistry";

const issue = (code, severity, message, details = {}) => ({
  code, severity, message, ...details,
});

/**
 * Validate ONE visual edge. Returns diagnostics, never throws for unknown ports.
 * ROS topic names and ROS message payload types are intentionally not conflated.
 */
export function validateConnection(connection, nodes = []) {
  const nodeById = new Map(nodes.map((node) => [node.id, node]));
  const source = nodeById.get(connection?.source);
  const target = nodeById.get(connection?.target);
  const errors = [];
  const warnings = [];

  if (!source || !target) {
    errors.push(issue("MISSING_NODE", "error", "La conexión referencia un nodo inexistente.", {
      edgeId: connection?.id, sourceId: connection?.source, targetId: connection?.target,
    }));
    return { valid: false, errors, warnings };
  }

  const sourceContract = getPortContract(source, "source", connection.sourceHandle);
  const targetContract = getPortContract(target, "target", connection.targetHandle);
  const produced = describePortType(sourceContract, "source");
  const accepted = describePortType(targetContract, "target");

  // Known incompatible types are rejected. Unknown endpoints remain supported
  // until the other block implementations are registered.
  if (produced?.length && accepted?.length &&
      !produced.includes("any") && !accepted.includes("any") &&
      !produced.some((type) => accepted.includes(type))) {
    errors.push(issue("TYPE_MISMATCH", "error",
      `Tipos incompatibles: ${produced.join(" | ")} → ${accepted.join(" | ")}.`, {
        edgeId: connection.id,
        sourceId: source.id,
        targetId: target.id,
        sourceHandle: connection.sourceHandle,
        targetHandle: connection.targetHandle,
        actualTypes: produced,
        expectedTypes: accepted,
      }));
  }
  return { valid: errors.length === 0, errors, warnings };
}

export function checkAllConnections(nodes = [], edges = []) {
  const errors = [];
  const warnings = [];
  for (const edge of edges) {
    const result = validateConnection(edge, nodes);
    errors.push(...result.errors);
    warnings.push(...result.warnings);
  }
  return { valid: errors.length === 0, errors, warnings };
}
