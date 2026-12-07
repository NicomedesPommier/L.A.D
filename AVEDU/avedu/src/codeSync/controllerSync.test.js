import {
  readRosParameters, buildSourceMetadata, attachSourceMetadata,
  readSourceMetadata, reconcilePythonToGraph, rebaseSourceMetadata,
} from "./syncEngine";

function pidCode(kp = "1.0", ki = "0.0", kd = "0.0") {
  return `#!/usr/bin/env python3
class PID:
    def __init__(self):
        self.declare_parameter('kp', ${kp})
        self.declare_parameter('ki', ${ki})
        self.declare_parameter('kd', ${kd})
        self._pub = self.create_publisher(Float32, topic, 10)
        self._timer = self.create_timer(0.05, self._timer_cb)
`;
}
function pursuitCode({odom="/robot/odom",path="/robot/planned_path",cmd="/robot/cmd_vel",speed="0.400",lookahead="0.600",goal="0.250"}={}) {
  return `#!/usr/bin/env python3
class PurePursuit:
    def __init__(self):
        self.declare_parameter('odom_topic', '${odom}')
        self.declare_parameter('path_topic', '${path}')
        self.declare_parameter('cmd_vel_topic', '${cmd}')
        self.declare_parameter('speed', ${speed})
        self.declare_parameter('lookahead', ${lookahead})
        self.declare_parameter('goal_tolerance', ${goal})
        self._pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self._timer = self.create_timer(1.0/20.0, self._control)
`;
}
const graph = (type, data) => ({
  nodes: [ {id:"ctrl",type,data}, {id:"tocode",type:"toCode",data:{}} ],
  edges: [{id:"e1",source:"ctrl",target:"tocode",sourceHandle:"out",targetHandle:"in"}],
});
function tagged(g, code) { return attachSourceMetadata(code, buildSourceMetadata(g,"tocode","controller.canvas",code)); }

test("PID generated gains include valid zero Ki/Kd", () => {
  expect(readRosParameters(pidCode(),"pidController")).toEqual({kp:"1",ki:"0",kd:"0"});
});
test("PID negative and zero gains are preserved", () => {
  expect(readRosParameters(pidCode("-0.5","0","2e-3"),"pidController")).toEqual({kp:"-0.5",ki:"0",kd:"0.002"});
});
test("Python -> PID gains and rebase allow multiple edits", () => {
  const g = graph("pidController",{kp:"1.0",ki:"0.0",kd:"0.0"});
  const firstCode = tagged(g,pidCode()).replace("'kp', 1.0", "'kp', 2.5").replace("'ki', 0.0", "'ki', 0.2");
  expect(readSourceMetadata(firstCode).sourceType).toBe("pidController");
  const first = reconcilePythonToGraph(firstCode,g);
  expect(first.graph.nodes[0].data).toMatchObject({kp:"2.5",ki:"0.2",kd:"0.0"});
  const again = rebaseSourceMetadata(firstCode,first.graph).replace("'kp', 2.5", "'kp', 3.25");
  expect(reconcilePythonToGraph(again,first.graph).graph.nodes[0].data.kp).toBe("3.25");
});
test("PID refuses concurrent graph changes", () => {
  const g = graph("pidController",{kp:"1.0",ki:"0.0",kd:"0.0"});
  const edit = tagged(g,pidCode()).replace("'kp', 1.0", "'kp', 4.0");
  g.nodes[0].data.kp = "9";
  expect(() => reconcilePythonToGraph(edit,g)).toThrow("Conflicto");
});
test("PID refuses duplicate gain declarations", () => {
  expect(() => readRosParameters(pidCode().replace("self.declare_parameter('kd', 0.0)", "self.declare_parameter('kd', 0.0)\n        self.declare_parameter('kd', 0.0)"), "pidController")).toThrow("una sola declaración");
});
test("PID metadata supports missing fields via template defaults", () => {
  const g = graph("pidController", {});
  expect(buildSourceMetadata(g,"tocode","controller.canvas",pidCode()).original).toEqual({kp:"1",ki:"0",kd:"0"});
});
test("Pure Pursuit reads topic and numeric parameters", () => {
  expect(readRosParameters(pursuitCode(),"purePursuit")).toEqual({
    odomTopic:"/robot/odom",pathTopic:"/robot/planned_path",cmdVelTopic:"/robot/cmd_vel",
    speed:"0.4",lookahead:"0.6",goalTolerance:"0.25"
  });
});
test("Pure Pursuit demaps namespace and updates lookahead and speed", () => {
  const g = graph("purePursuit",{odomTopic:"/odom",pathTopic:"/planned_path",cmdVelTopic:"/cmd_vel",speed:0.4,lookahead:0.6,goalTolerance:0.25});
  const edit = tagged(g,pursuitCode())
    .replace("'odom_topic', '/robot/odom'", "'odom_topic', '/robot/local_odom'")
    .replace("'speed', 0.400", "'speed', 0.55")
    .replace("'lookahead', 0.600", "'lookahead', 1.2");
  const out = reconcilePythonToGraph(edit,g);
  expect(out.graph.nodes[0].data).toMatchObject({odomTopic:"/local_odom",speed:"0.55",lookahead:"1.2"});
});
test("Pure Pursuit rejects workspace namespace changes", () => {
  const g = graph("purePursuit",{odomTopic:"/odom",pathTopic:"/planned_path",cmdVelTopic:"/cmd_vel",speed:0.4,lookahead:0.6,goalTolerance:0.25});
  const edit = tagged(g,pursuitCode()).replace("'/robot/odom'","'/another/odom'");
  expect(() => reconcilePythonToGraph(edit,g)).toThrow("namespace");
});
test("Pure Pursuit refuses nonpositive lookahead", () => {
  expect(() => readRosParameters(pursuitCode({lookahead:"0.0"}),"purePursuit")).toThrow("inválido");
});
test("Stanley is not silently tagged as Python sync source", () => {
  const g = graph("stanleyController",{stanleyGain:"1.0"});
  expect(buildSourceMetadata(g,"tocode","stanley.canvas",pidCode())).toBeNull();
});
