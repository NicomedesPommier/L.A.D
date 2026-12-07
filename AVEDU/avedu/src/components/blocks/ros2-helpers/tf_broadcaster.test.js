import { generateTfBroadcasterCode, resolveTfParent, tfFrameName } from "./tf_broadcaster";

const nodes = [
  { id: "w", type: "tfWorld", data: { frameId: "base_link" } },
  { id: "f", type: "tfFrame", data: { frameId: "lidar_link", position: { x: 0.1, y: 0, z: 0.08 }, rotation: { roll: 0, pitch: 0, yaw: 1 } } },
  { id: "c", type: "tfChild", data: { childFrameId: "/camera_link", broadcastType: "dynamic" } },
];
const edges = [
  { source: "w", target: "f", targetHandle: "parent_frame" },
  { source: "f", target: "c", targetHandle: "parent_frame" },
];

describe("tf_broadcaster", () => {
  test("the parent frame is the block wired into the parent handle", () => {
    expect(resolveTfParent("f", nodes, edges)).toBe("base_link");
    expect(resolveTfParent("c", nodes, edges)).toBe("lidar_link");
    expect(resolveTfParent("unwired", nodes, edges)).toBe("world");
    expect(tfFrameName(nodes[2].data)).toBe("camera_link");
  });

  test("a static frame declares float parameters and the live-params hook", () => {
    const code = generateTfBroadcasterCode(nodes[1].data, "base_link");
    expect(code).toContain("class LidarLinkTfBroadcaster(Node)");
    expect(code).toContain("self.declare_parameter('parent_frame', 'base_link')");
    expect(code).toContain("self.declare_parameter('x', 0.1)");
    expect(code).toContain("self.declare_parameter('y', 0.0)");      // 0 must stay a float for ROS
    expect(code).toContain("self.declare_parameter('yaw', 1.0)");
    expect(code).toContain("self.declare_parameter('static', True)");
    expect(code).toContain("add_on_set_parameters_callback(live_params(self");
    expect(code).not.toContain("tf_transformations");                // not installed in the containers
  });

  test("a dynamic frame and the two refusals", () => {
    expect(generateTfBroadcasterCode(nodes[2].data, "lidar_link")).toContain("self.declare_parameter('static', False)");
    expect(generateTfBroadcasterCode({ frameId: " " })).toMatch(/^# Give this frame a name/);
    expect(generateTfBroadcasterCode({ frameId: "a" }, "a")).toMatch(/^# A frame cannot be its own parent/);
  });
});
