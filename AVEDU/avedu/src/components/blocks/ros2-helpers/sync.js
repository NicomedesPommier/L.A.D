// Orchestrator: walk toCode nodes, pick a code generator based on the
// connected source node type, and patch the preview into the toCode node.

import { computePackageData, buildCreatePkgCmd } from "./package";
import { generatePublisherCode, generateSubscriberCode } from "./pubsub";
import { buildRosRunCmd, generateLaunchFileCode } from "./launch";
import { generateLaneDetectionCode, generateObstacleDetectorCode } from "./perception";
import {
  generatePIDErrorCode,
  generatePIDControllerCode,
  generateVelocityCommandCode,
} from "./control";
import { generateConstantFloatCode } from "./constant_float";
import { generateEquationLawCode } from "./equation_law";
import { generatePurePursuitCode } from "./pure_pursuit";
import { generateStanleyCode } from "./stanley";
import { generateSdcsRoadmapCode } from "./sdcs_roadmap";
import { resolveFollowerInputs } from "./path_follower";
import { generateLidarCenteringCode } from "./lidar_centering";
import { generateTrafficLightDetectorCode } from "./traffic_light_detector";
import { generatePedestrianDetectorCode } from "./pedestrian_detector";
import { generateLaneletMapCode } from "./lanelet_map";
import { generateRouteGoalCode } from "./route_goal";
import { generateNav2PlannerCode } from "./nav2_planner";
import { generateParkCode } from "./park";
import { generateRouteTrackerCode } from "./route_tracker";
import { generateSteeringControllerCode } from "./steering_controller";
import { generateSpeedReferenceCode } from "./speed_reference";
import { generateSpeedControllerCode } from "./speed_controller";
import { generateVehicleInterfaceCode } from "./vehicle_interface";
import { generateQCarOdometryCode } from "./qcar_odometry";
import { generateSteeringCalibrationCode } from "./steering_calibration";
import { generateSurroundBevCode } from "./surround_bev";
import { generateBevLaneCode } from "./bev_lane";
import { generateLaneLocalizerCode } from "./lane_localizer";
import { generateBevCalibrationCode } from "./bev_calibration";
import { generateQCarTeleopCode } from "./qcar";
import { generateTfBroadcasterCode, resolveTfParent } from "./tf_broadcaster";
import { generateNav2NavigateToPoseCode } from "./nav2";

// Source-node type → preview generator. Each generator gets the source node
// (and full graph context where it needs sibling nodes).
const GENERATORS = [
  {
    type: "createPackage",
    build: (src, _toCode, ctx) => {
      const pkgData = computePackageData(src.id, ctx.nodes, ctx.edges);
      return pkgData ? buildCreatePkgCmd(pkgData) : "";
    },
  },
  {
    type: "rosPublisher",
    build: (src, _toCode, ctx) => {
      // A keyboardInput (or similar) wired into the publisher's "data" handle
      // promotes the generated code to event-driven teleop.
      const inputEdge = ctx.edges.find(
        (e) => e.target === src.id && e.targetHandle === "data"
      );
      const inputNode = inputEdge
        ? ctx.nodes.find((n) => n.id === inputEdge.source)
        : null;
      return generatePublisherCode(src.data, inputNode);
    },
  },
  { type: "rosSubscriber",     build: (src) => generateSubscriberCode(src.data) },
  { type: "rosRun",            build: (src) => buildRosRunCmd(src.data) },
  {
    type: "launchFile",
    build: (src, _toCode, ctx) => {
      const execNodes = ctx.edges
        .filter((e) => e.target === src.id)
        .map((e) => ctx.nodes.find((n) => n.id === e.source))
        .filter((n) => n && n.type === "launchExecutable");
      return generateLaunchFileCode(src.data, execNodes);
    },
  },
  { type: "laneDetection",     build: (src) => generateLaneDetectionCode(src.data) },
  { type: "pidError",          build: (src) => generatePIDErrorCode(src.data) },
  { type: "pidController",     build: (src) => generatePIDControllerCode(src.data) },
  { type: "velocityCommand",   build: (src) => generateVelocityCommandCode(src.data) },
  { type: "obstacleDetector",  build: (src) => generateObstacleDetectorCode(src.data) },
  { type: "lidarCentering",    build: (src) => generateLidarCenteringCode(src.data) },
  { type: "trafficLightDetector", build: (src) => generateTrafficLightDetectorCode(src.data) },
  { type: "pedestrianDetector", build: (src) => generatePedestrianDetectorCode(src.data) },
  { type: "laneletMap",         build: (src) => generateLaneletMapCode(src.data) },
  { type: "routeGoal",          build: (src) => generateRouteGoalCode(src.data) },
  { type: "nav2Planner",        build: (src) => generateNav2PlannerCode(src.data) },
  { type: "parkCar",            build: (src) => generateParkCode(src.data) },
  { type: "routeTracker", build: (src) => generateRouteTrackerCode(src.data) },
  { type: "steeringController", build: (src) => generateSteeringControllerCode(src.data) },
  { type: "speedReference", build: (src) => generateSpeedReferenceCode(src.data) },
  { type: "speedController", build: (src) => generateSpeedControllerCode(src.data) },
  { type: "vehicleInterface", build: (src) => generateVehicleInterfaceCode(src.data) },
  { type: "qcarOdometry", build: (src) => generateQCarOdometryCode(src.data) },
  { type: "steeringCalibration", build: (src) => generateSteeringCalibrationCode(src.data) },
  { type: "surroundBev", build: (src) => generateSurroundBevCode(src.data) },
  { type: "bevLane", build: (src) => generateBevLaneCode(src.data) },
  { type: "laneLocalizer", build: (src) => generateLaneLocalizerCode(src.data) },
  { type: "bevCalibration", build: (src) => generateBevCalibrationCode(src.data) },
  { type: "constantFloat",     build: (src) => generateConstantFloatCode(src.data) },
  // TF Frame / Child Frame: one TF broadcaster node; its parent is the block on the "parent" handle.
  ...["tfFrame", "tfChild"].map((type) => ({
    type,
    build: (src, _toCode, ctx) =>
      generateTfBroadcasterCode(src.data, resolveTfParent(src.id, ctx.nodes, ctx.edges)),
  })),
  { type: "equationLaw",       build: (src) => generateEquationLawCode(src.data) },
  {
    type: "purePursuit",
    // Same follower inputs as SDCS Roadmap (speed ctrl, v_ref, stop, ...).
    build: (src, _toCode, ctx) =>
      generatePurePursuitCode(src.data, resolveFollowerInputs(src.id, ctx.nodes, ctx.edges)),
  },
  {
    type: "stanleyController",
    build: (src, toCode, ctx) => ctx.edges.some((e) =>
      e.source === src.id && e.target === toCode.id && e.sourceHandle === "code"
    ) ? generateStanleyCode(src.data) : "",
  },
  { type: "nav2NavigateToPose", build: (src) => generateNav2NavigateToPoseCode(src.data) },
  {
    type: "sdcsRoadmap",
    // Steering / speed / setpoint / stop blocks wired into its input handles
    // configure the generated follower.
    build: (src, _toCode, ctx) =>
      generateSdcsRoadmapCode(src.data, resolveFollowerInputs(src.id, ctx.nodes, ctx.edges)),
  },
  { type: "qcarTeleop",        build: (src) => generateQCarTeleopCode(src.data) },
  {
    type: "customNode",
    build: (src) => src.data?.definition?.code || "",
  },
];

function buildPreview(toCodeNode, ctx) {
  const incomingEdges = ctx.edges.filter((e) => e.target === toCodeNode.id);
  const sources = incomingEdges
    .map((e) => ctx.nodes.find((n) => n.id === e.source))
    .filter(Boolean);

  // Multiple wires can hit a toCode node; later generators in GENERATORS used
  // to win (the original was a chain of if-statements that overwrote
  // `newPreview`). Preserve that order-of-last-write semantic.
  let preview = "";
  for (const gen of GENERATORS) {
    const src = sources.find((n) => n.type === gen.type);
    if (!src) continue;
    preview = gen.build(src, toCodeNode, ctx);
  }
  return { preview, inCount: incomingEdges.length };
}

export function syncRos2Commands(nodes, edges, setNodes) {
  const toCodeNodes = nodes.filter((n) => n.type === "toCode");
  if (toCodeNodes.length === 0) return;

  const ctx = { nodes, edges };
  const updates = [];

  for (const toCodeNode of toCodeNodes) {
    const { preview, inCount } = buildPreview(toCodeNode, ctx);

    const currentPreview = toCodeNode.data?.preview || "";
    const currentInCount = Number(toCodeNode.data?.inCount || 0);

    if (currentPreview !== preview || currentInCount !== inCount) {
      updates.push({ id: toCodeNode.id, preview, inCount });
    }
  }

  if (updates.length === 0) return;

  setNodes((nds) =>
    nds.map((n) => {
      const update = updates.find((u) => u.id === n.id);
      if (!update) return n;
      return {
        ...n,
        data: {
          ...n.data,
          preview: update.preview,
          inCount: update.inCount,
        },
      };
    })
  );
}
