import {
  readRosParameters, buildSourceMetadata, attachSourceMetadata,
  readSourceMetadata, reconcilePythonToGraph, rebaseSourceMetadata,
} from "./syncEngine";

const generated = (topic = "/workspace/chatter", freq = "1.00") => `#!/usr/bin/env python3
import rclpy
class Publisher:
    def __init__(self):
        self.declare_parameter('topic_name', '${topic}')
        self.declare_parameter('queue_size', 10)
        self.declare_parameter('publish_frequency', ${freq})
        self.publisher_ = self.create_publisher(String, topic, q_size)
`;
const subscriber = `#!/usr/bin/env python3
class Subscriber:
    def __init__(self):
        self.declare_parameter('topic_name', '/chatter')
        self.declare_parameter('queue_size', 10)
        self.subscription = self.create_subscription(String, topic, self.cb, q_size)
`;
const graph = () => ({
  nodes: [
    { id: "pub1", type: "rosPublisher", data: { topicName: "/chatter", queueSize: "10", frequency: "1.0", msgType: "String" } },
    { id: "tocode1", type: "toCode", data: {} },
  ],
  edges: [{ id: "e1", source: "pub1", target: "tocode1", sourceHandle: "out", targetHandle: "in" }],
});
const linked = () => {
  const metadata = buildSourceMetadata(graph(), "tocode1", "robot.canvas", generated());
  return attachSourceMetadata(generated(), metadata);
};

test("reads original generated Publisher parameters", () => {
  expect(readRosParameters(generated(), "rosPublisher")).toEqual({topicName:"/workspace/chatter",queueSize:"10",frequency:"1"});
});
test("reads original generated Subscriber parameters", () => {
  expect(readRosParameters(subscriber, "rosSubscriber")).toEqual({topicName:"/chatter",queueSize:"10"});
});
test("stamp preserves executable shebang and graph provenance", () => {
  const code = linked();
  expect(code.startsWith("#!/usr/bin/env python3\n# LAD_BLOCK_SYNC_V1:")).toBe(true);
  expect(readSourceMetadata(code).sourceNodeId).toBe("pub1");
});
test("roundtrip Python namespace topic and frequency to visible Publisher graph", () => {
  const code = linked().replace("self.declare_parameter('topic_name', '/workspace/chatter')", "self.declare_parameter('topic_name', '/workspace/new_topic')").replace("self.declare_parameter('publish_frequency', 1.00)", "self.declare_parameter('publish_frequency', 2.50)");
  const result = reconcilePythonToGraph(code, graph());
  expect(result.status).toBe("updated");
  expect(result.graph.nodes[0].data.topicName).toBe("/new_topic");
  expect(result.graph.nodes[0].data.frequency).toBe("2.5");
  expect(result.graph.nodes[0].data.msgType).toBe("String");
});
test("no actual changes means no graph mutation", () => {
  const start = graph();
  const result = reconcilePythonToGraph(linked(), start);
  expect(result.status).toBe("no_changes");
  expect(result.graph).toBe(start);
});
test("refuses changed namespace", () => {
  const code = linked().replace("self.declare_parameter('topic_name', '/workspace/chatter')", "self.declare_parameter('topic_name', '/other_ws/chatter')");
  expect(() => reconcilePythonToGraph(code, graph())).toThrow("namespace");
});
test("refuses a parameter controlled by another block", () => {
  const start = graph();
  start.edges.push({ source: "setpoint", target: "pub1", targetHandle: "topic" });
  const code = linked().replace("self.declare_parameter('topic_name', '/workspace/chatter')", "self.declare_parameter('topic_name', '/workspace/new_topic')");
  expect(() => reconcilePythonToGraph(code, start)).toThrow("controlado");
});
test("refuses concurrent edits in graph and Python", () => {
  const start = graph();
  start.nodes[0].data.frequency = "5.0";
  const code = linked().replace("self.declare_parameter('publish_frequency', 1.00)", "self.declare_parameter('publish_frequency', 2.50)");
  expect(() => reconcilePythonToGraph(code, start)).toThrow("Conflicto");
});
test("refuses ambiguous declarations", () => {
  const code = generated().replace("self.declare_parameter('queue_size', 10)","self.declare_parameter('queue_size', 10)\n        self.declare_parameter('queue_size', 20)");
  expect(() => readRosParameters(code, "rosPublisher")).toThrow("una sola declaración");
});
test("does not tag a Publisher routed through keyboard teleop", () => {
  const g = graph();
  g.edges.push({ source: "keyboard", target: "pub1", targetHandle: "data" });
  expect(buildSourceMetadata(g,"tocode1","robot.canvas",generated())).toBeNull();
});
test("ordinary Python without a tag does not alter blocks", () => {
  const original = graph();
  const result = reconcilePythonToGraph("print('hi')",original);
  expect(result.status).toBe("unlinked");
});
test("Subscriber topic and queue roundtrip", () => {
  const g = {
    nodes: [{ id: "sub", type: "rosSubscriber", data: { topicName: "/chatter", queueSize: "10" } }, { id: "to", type: "toCode", data: {} }],
    edges: [{ source: "sub", target: "to", sourceHandle: "out", targetHandle: "in" }],
  };
  const marker = buildSourceMetadata(g, "to", "subscriber.canvas", subscriber);
  const edited = attachSourceMetadata(subscriber, marker)
    .replace("self.declare_parameter('topic_name', '/chatter')", "self.declare_parameter('topic_name', '/events')")
    .replace("self.declare_parameter('queue_size', 10)", "self.declare_parameter('queue_size', 20)");
  const out = reconcilePythonToGraph(edited, g);
  expect(out.graph.nodes[0].data.topicName).toBe("/events");
  expect(out.graph.nodes[0].data.queueSize).toBe("20");
});
test("rebase lets the same linked Python file sync multiple times", () => {
  const firstEdit = linked().replace("self.declare_parameter('publish_frequency', 1.00)", "self.declare_parameter('publish_frequency', 3.00)");
  const first = reconcilePythonToGraph(firstEdit, graph());
  const rebasedCode = rebaseSourceMetadata(firstEdit, first.graph);
  const secondEdit = rebasedCode.replace("self.declare_parameter('publish_frequency', 3.00)", "self.declare_parameter('publish_frequency', 4.00)");
  const second = reconcilePythonToGraph(secondEdit, first.graph);
  expect(second.graph.nodes[0].data.frequency).toBe("4");
});
