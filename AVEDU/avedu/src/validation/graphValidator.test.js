import { validateConnection } from "./connectionValidator";
import { validateGraph } from "./graphValidator";

const n = (id, type, data = {}) => ({ id, type, data });
const edge = (source, sourceHandle, target, targetHandle) => ({
  id: `${source}_${sourceHandle}_to_${target}_${targetHandle}`,
  source, sourceHandle, target, targetHandle,
});

test("accepts a controller slot connected to the A/B bench", () => {
  const nodes = [n("slot", "controllerSlot"), n("bench", "controllerABBench")];
  expect(validateConnection(edge("slot", "controller", "bench", "slot_a"), nodes).valid).toBe(true);
});

test("accepts a recorder trial report connected to the A/B bench", () => {
  const nodes = [n("rec", "inBrowserMetricsRecorder"), n("bench", "controllerABBench")];
  expect(validateConnection(edge("rec", "trial_report", "bench", "trial_report"), nodes).valid).toBe(true);
});

test("rejects a recorder report connected as a controller candidate", () => {
  const nodes = [n("rec", "inBrowserMetricsRecorder"), n("bench", "controllerABBench")];
  const result = validateConnection(edge("rec", "trial_report", "bench", "slot_a"), nodes);
  expect(result.valid).toBe(false);
  expect(result.errors[0].code).toBe("TYPE_MISMATCH");
});

test("unknown ports do not block existing custom blocks", () => {
  const nodes = [n("custom", "customNode"), n("code", "toCode")];
  expect(validateConnection(edge("custom", "anything", "code", "in"), nodes).valid).toBe(true);
});

test("detects a missing configured topic", () => {
  const report = validateGraph([n("sub", "rosSubscriber", { topicName: "" })], []);
  expect(report.errors.map((e) => e.code)).toContain("TOPIC_NAME_EMPTY");
});

test("detects conflicting ROS types on the same named topic", () => {
  const nodes = [
    n("pub", "rosPublisher", { topicName: "/test", msgPackage: "std_msgs", msgType: "String" }),
    n("sub", "rosSubscriber", { topicName: "/test", msgPackage: "std_msgs", msgType: "Float64" }),
  ];
  expect(validateGraph(nodes, []).errors.map((e) => e.code)).toContain("ROS_TOPIC_TYPE_MISMATCH");
});

test("warns about explicit different namespaces in recorder topics", () => {
  const nodes = [n("rec", "inBrowserMetricsRecorder", {
    odomTopic: "/robot1/odom", pathTopic: "/robot2/planned_path", commandTopic: "/robot1/cmd_vel",
  })];
  expect(validateGraph(nodes, []).warnings.map((e) => e.code)).toContain("NAMESPACE_MISMATCH");
});
