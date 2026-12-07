const issue = (code, message, nodeId, details = {}) => ({
  code, severity: "warning", message, nodeId, ...details,
});

// Only compare explicitly-qualified ROS namespaces. Relative names or bare
// names such as /odom remain valid and are resolved by ROS/workspace runtime.
export function explicitNamespace(topicName) {
  if (typeof topicName !== "string" || !topicName.startsWith("/")) return null;
  const parts = topicName.split("/").filter(Boolean);
  if (parts.length < 2) return null;
  return `/${parts.slice(0, -1).join("/")}`;
}

export function validateNamespaces(nodes = []) {
  const warnings = [];
  for (const node of nodes) {
    const d = node.data || {};
    // For one recorder, odometry / path / command should normally refer to the
    // same vehicle. This is a heuristic: different namespaces can be valid.
    if (node.type !== "inBrowserMetricsRecorder") continue;
    const topics = [d.odomTopic, d.pathTopic, d.commandTopic]
      .filter((name) => typeof name === "string" && name.trim());
    const distinct = [...new Set(topics.map(explicitNamespace).filter(Boolean))];
    if (distinct.length > 1) {
      warnings.push(issue("NAMESPACE_MISMATCH",
        `Los tópicos del recorder usan namespaces diferentes: ${distinct.join(", ")}. Revisa el vehículo/workspace.`,
        node.id, { namespaces: distinct }));
    }
  }
  return { warnings };
}
