import { generateStanleyCode } from "../components/blocks/ros2-helpers/stanley";
import {
  readRosParameters,
  buildSourceMetadata,
  attachSourceMetadata,
  reconcilePythonToGraph,
  rebaseSourceMetadata,
} from "./syncEngine";

const config = {
  odomTopic: "/odom", pathTopic: "/planned_path", cmdVelTopic: "/cmd_vel",
  cruiseSpeed: "0.4", stanleyGain: "1.0", softeningTerm: "0.1",
  wheelbase: "0.26", maxSteering: "0.45",
};
const generate = (overrides = {}) => generateStanleyCode({ ...config, ...overrides });
const graph = (data = config, sourceHandle = "code") => ({
  nodes: [
    { id: "s1", type: "stanleyController", data: { ...data } },
    { id: "c1", type: "toCode", data: {} },
  ],
  edges: [
    { id: "e1", source: "s1", target: "c1", sourceHandle, targetHandle: "in" },
  ],
});
function linked(g, python = generate()) {
  return attachSourceMetadata(python, buildSourceMetadata(g, "c1", "stanley.canvas", python));
}

test("Stanley generates expected ROS 2 control interfaces", () => {
  const py = generate();
  expect(py).toContain("self.create_publisher(");
  expect(py).toContain("self.create_subscription(");
  expect(py).toContain("self.create_timer(");
  expect(py).toContain("twist.angular.z = self._speed * math.tan(delta) / self._wheelbase");
  expect(py).toContain("self._odom_frame != self._path_frame");
});

test("Stanley literal parameters match block configuration", () => {
  const parsed = readRosParameters(generate(), "stanleyController");
  expect(parsed).toMatchObject({
    cruiseSpeed: "0.4", stanleyGain: "1", softeningTerm: "0.1",
    wheelbase: "0.26", maxSteering: "0.45",
  });
});

test("Stanley code handle is linked; benchmark handle is not", () => {
  expect(buildSourceMetadata(graph(), "c1", "stanley.canvas", generate())).toMatchObject({
    sourceType: "stanleyController", sourceNodeId: "s1",
  });
  expect(buildSourceMetadata(graph(config, "controller"), "c1", "stanley.canvas", generate())).toBeNull();
});

test("Stanley Python edits synchronize numeric gains and wheelbase", () => {
  const g = graph();
  const edited = linked(g)
    .replace("'stanley_gain', 1.000", "'stanley_gain', 2.500")
    .replace("'wheelbase', 0.260", "'wheelbase', 0.310");
  const out = reconcilePythonToGraph(edited, g);
  expect(out.status).toBe("updated");
  expect(out.graph.nodes[0].data.stanleyGain).toBe("2.5");
  expect(out.graph.nodes[0].data.wheelbase).toBe("0.31");
});

test("Stanley supports multiple successive Python edits", () => {
  const g = graph();
  const firstCode = linked(g).replace("'stanley_gain', 1.000", "'stanley_gain', 2.500");
  const first = reconcilePythonToGraph(firstCode, g);
  const again = rebaseSourceMetadata(firstCode, first.graph).replace(
    "'stanley_gain', 2.500", "'stanley_gain', 3.000"
  );
  expect(reconcilePythonToGraph(again, first.graph).graph.nodes[0].data.stanleyGain).toBe("3");
});

test("Stanley protects concurrent visual edits", () => {
  const g = graph();
  const edited = linked(g).replace("'stanley_gain', 1.000", "'stanley_gain', 2.500");
  const changedGraph = graph({ ...config, stanleyGain: "3.0" });
  expect(() => reconcilePythonToGraph(edited, changedGraph)).toThrow(/Conflicto/);
});

test("Stanley refuses invalid numeric parameters", () => {
  expect(() => generate({ stanleyGain: -1 })).toThrow(/Invalid/);
  expect(() => generate({ cruiseSpeed: 0 })).toThrow(/Invalid/);
  expect(() => generate({ softeningTerm: 0 })).toThrow(/Invalid/);
  expect(() => generate({ maxSteering: 1.5 })).toThrow(/1.2/);
  expect(readRosParameters(generate({ stanleyGain: 0 }), "stanleyController").stanleyGain).toBe("0");
});

test("Stanley refuses missing/duplicate declarations", () => {
  const py = generate();
  expect(() => readRosParameters(py.replace(/.*self\.declare_parameter\('wheelbase'.*\n/, ""), "stanleyController"))
    .toThrow(/una sola declaración/);
  expect(() => readRosParameters(py.replace(
    "self.declare_parameter('wheelbase', 0.260)",
    "self.declare_parameter('wheelbase', 0.260)\n        self.declare_parameter('wheelbase', 0.260)"
  ), "stanleyController")).toThrow(/una sola declaración/);
});

test("Stanley does not accept workspace namespace changes", () => {
  const g = graph();
  const tagged = linked(g);
  const meta = buildSourceMetadata(g, "c1", "stanley.canvas", generate());
  // Test with a fake namespace prefix inserted in the Python source and metadata.
  const code = generate().replace("'/odom'", "'/robot/odom'")
    .replace("'/planned_path'", "'/robot/planned_path'")
    .replace("'/cmd_vel'", "'/robot/cmd_vel'");
  const m = buildSourceMetadata(g, "c1", "stanley.canvas", code);
  const edited = attachSourceMetadata(code, m).replace("'/robot/odom'", "'/other/odom'");
  expect(() => reconcilePythonToGraph(edited, g)).toThrow(/namespace/);
  expect(meta).not.toBeNull();
  expect(tagged).toContain("LAD_BLOCK_SYNC_V1");
});
