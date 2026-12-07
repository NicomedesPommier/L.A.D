import React from "react";
import makeSignalNode from "./components/SignalNode";
import { BEV_CAMERA_MODELS, WHITE_BALANCE_MODES } from "./ros2-helpers/surround_bev";
import { BEV_LANE_COLOURS } from "./ros2-helpers/bev_lane";
import { SDCS_LANE_WIDTH } from "../../config/sdcsMat";

// Camera feedback for the driving stack: the four CSI cameras → a 360° bird's-eye
// view → where the car is in its lane (metres, radians) → odometry corrected
// against the map route. Each block is ONE ROS node linked by topics:
//
//   /camera/csi_*/compressed → Surround BEV → /bev/image → BEV Lane Detection → /lane_obs ─┐
//   QCar Odometry → /odom_raw ───────────────────────────────────────────────────────────────┼─▶ Lane Localizer → /odom_est
//   Lanelet2 Map → /planned_path ────────────────────────────────────────────────────────────┘
// Generators: ros2-helpers/{surround_bev,bev_lane,lane_localizer}.js

const opts = (list) => list.map((v) => ({ value: v, label: v }));

export const SURROUND_BEV_FIELDS = [
  { key: "nodeName",    label: "Node name",                         def: "surround_bev" },
  { key: "frontTopic",  label: "Front camera",                      def: "/camera/csi_front/compressed" },
  { key: "rightTopic",  label: "Right camera",                      def: "/camera/csi_right/compressed" },
  { key: "backTopic",   label: "Back camera",                       def: "/camera/csi_back/compressed" },
  { key: "leftTopic",   label: "Left camera",                       def: "/camera/csi_left/compressed" },
  { key: "outputTopic", label: "BEV image out",                     def: "/bev/image" },
  { key: "rateHz",      label: "Rate (Hz)",                         def: 10, type: "number", step: "1" },
  { key: "pxPerM",      label: "Resolution (px per m, live)",       def: 150, type: "number", step: "10" },
  { key: "forward",     label: "Ground ahead (m, live)",            def: 1.0, type: "number", step: "0.1" },
  { key: "back",        label: "Ground behind (m, live)",           def: 0.8, type: "number", step: "0.1" },
  { key: "side",        label: "Ground each side (m, live)",        def: 0.6, type: "number", step: "0.1" },
  { key: "cameraModel", label: "Lens model (live)",                 def: "fisheye", type: "select", options: opts(BEV_CAMERA_MODELS) },
  { key: "intrinsics",  label: "fx, fy, cx, cy (live)",             def: "318.86, 312.14, 401.34, 201.5" },
  { key: "calibWidth",  label: "…measured at image width (px)",     def: 820, type: "number", step: "1" },
  { key: "distortion",  label: "Distortion (fisheye k1..k4, live)", def: "0, 0, 0, 0" },
  { key: "camHeight",   label: "Camera height (m, live)",           def: 0.093, type: "number", step: "0.005" },
  { key: "pitchDeg",    label: "Camera tilt down (°, live)",        def: 0, type: "number", step: "0.5" },
  { key: "poseFront",   label: "Front pose x, y, yaw°[, tilt°] (live)", def: "0.192, 0.0, 0" },
  { key: "poseRight",   label: "Right pose x, y, yaw°[, tilt°] (live)", def: "0.129, -0.068, -90" },
  { key: "poseBack",    label: "Back pose x, y, yaw°[, tilt°] (live)",  def: "-0.167, 0.0, 180" },
  { key: "poseLeft",    label: "Left pose x, y, yaw°[, tilt°] (live)",  def: "0.128, 0.052, 90" },
  { key: "maxRange",    label: "Ground range per camera (m, live)", def: 0.9, type: "number", step: "0.05" },
  { key: "refLaneWidth", label: "Lane guides on /bev/view (m, 0 = off, live)", def: SDCS_LANE_WIDTH, type: "number", step: "0.005" },
  { key: "decodeScale", label: "Decode at 1/N size",                def: 2, type: "number", step: "1" },
  { key: "whiteBalance", label: "White balance (live)",             def: "auto", type: "select", options: opts(WHITE_BALANCE_MODES) },
  { key: "wbGains",     label: "Fixed gains B, G, R (live)",        def: "1.0, 1.09, 0.92" },
];

export const SurroundBevNode = makeSignalNode({
  type: "surroundBev", title: <>&#127760; Surround BEV (360°)</>, accent: "blue",
  fields: SURROUND_BEV_FIELDS, outputs: [],
  hint: "Stitches the four CSI cameras into one top-down view of the ground around the car, in metres (Quanser's CSI calibration and camera mounts by default). /bev/image feeds BEV Lane Detection; for people there's /bev/view (blended, 10 cm grid, car, lane guides) and /bev/panorama (Quanser's 360 strip, front in the middle) — pick them in the Viz tab's BEV widget. Tune the geometry with the Camera & Lane Calibration block.",
  info: (v) => <>4 × <code>/camera/csi_*</code> &rarr; <code>{v.outputTopic}</code></>,
});

export const BEV_LANE_FIELDS = [
  { key: "nodeName",   label: "Node name",                         def: "bev_lane" },
  { key: "bevTopic",   label: "BEV image in",                      def: "/bev/image" },
  { key: "obsTopic",   label: "Lane observation out (JSON)",       def: "/lane_obs" },
  { key: "imageTopic", label: "Annotated image out",               def: "/bev_lane/image" },
  { key: "colours",    label: "Lane paint (live)",                 def: "white+yellow", type: "select", options: opts(BEV_LANE_COLOURS) },
  { key: "laneWidth",  label: "Lane width (m, live)",              def: SDCS_LANE_WIDTH, type: "number", step: "0.005" },
  { key: "tophatMin",  label: "Line: brighter than around it by (live)", def: 35, type: "number", step: "5" },
  { key: "lineMaxW",   label: "Line: max width (m, live)",         def: 0.06, type: "number", step: "0.005" },
  { key: "brightMin",  label: "Floor/kerb: min brightness (live)", def: 140, type: "number", step: "5" },
  { key: "satMax",     label: "Floor/kerb: max saturation (live)", def: 70, type: "number", step: "5" },
  { key: "darkMax",    label: "Road: max brightness (live)",       def: 110, type: "number", step: "5" },
  { key: "kerbMinArea", label: "Floor/kerb: min area (m², live)",  def: 0.02, type: "number", step: "0.005" },
  { key: "yellowHMin", label: "Yellow paint: hue from (0-179, live)", def: 15, type: "number", step: "1" },
  { key: "yellowHMax", label: "Yellow paint: hue to (live)",       def: 45, type: "number", step: "1" },
  { key: "yellowSMin", label: "Yellow paint: min saturation (live)", def: 35, type: "number", step: "5" },
  { key: "yellowVMin", label: "Yellow paint: min brightness (live)", def: 90, type: "number", step: "5" },
  { key: "xMin",       label: "Fit from (m, − = behind, live)",    def: -0.6, type: "number", step: "0.05" },
  { key: "xMax",       label: "Fit to (m ahead, live)",            def: 0.8, type: "number", step: "0.05" },
  { key: "search",     label: "Marking search ± (m, live)",        def: 0.07, type: "number", step: "0.01" },
  { key: "widthTol",   label: "Lane width tolerance ± (m, live)",  def: 0.05, type: "number", step: "0.005" },
  { key: "maxJump",    label: "Reject jumps over (m/frame, live)", def: 0.06, type: "number", step: "0.01" },
  { key: "minBands",   label: "Bands needed (live)",               def: 5, type: "number", step: "1" },
  { key: "kerbs",      label: "Kerb edge = lane edge (live)",      def: true, type: "bool" },
];

export const BevLaneNode = makeSignalNode({
  type: "bevLane", title: <>&#128739; BEV Lane Detection</>, accent: "blue",
  fields: BEV_LANE_FIELDS, outputs: [],
  hint: "Lane detection on the Surround BEV image: finds the lane's left and right markings behind, beside and ahead of the car and measures where the car is in its lane — offset in metres (+ = left of centre) and heading in radians (+ = pointing left of the lane). Feed it to the Lane Localizer. See the fit on /bev_lane/image in the Viz tab.",
  info: (v) => <><code>{v.bevTopic}</code> &rarr; <code>{v.obsTopic}</code></>,
});

export const LANE_LOCALIZER_FIELDS = [
  { key: "nodeName",       label: "Node name",                          def: "lane_localizer" },
  { key: "odomInTopic",    label: "Odometry in (QCar Odometry)",        def: "/odom_raw" },
  { key: "odomOutTopic",   label: "Corrected odometry out",             def: "/odom_est" },
  { key: "obsTopic",       label: "Lane observation in",                def: "/lane_obs" },
  { key: "pathTopic",      label: "Route in (lane centre line)",        def: "/planned_path" },
  { key: "enabled",        label: "Correct with the lane (live)",       def: true, type: "bool" },
  { key: "gainLateral",    label: "Sideways gain 0..1 (live)",          def: 0.3, type: "number", step: "0.05" },
  { key: "gainHeading",    label: "Heading gain 0..1 (live)",           def: 0.2, type: "number", step: "0.05" },
  { key: "gateLateral",    label: "Reject sideways jumps over (m, live)", def: 0.1, type: "number", step: "0.01" },
  { key: "gateHeadingDeg", label: "Reject heading jumps over (°, live)", def: 20, type: "number", step: "1" },
  { key: "minQuality",     label: "Min lane quality 0..1 (live)",       def: 0.4, type: "number", step: "0.05" },
  { key: "lostTopic",      label: "Lost out (Bool → Vehicle Interface stop)", def: "/lane_localizer/lost" },
  { key: "lostAfter",      label: "Lost after N rejected frames (0 = never, live)", def: 10, type: "number", step: "1" },
];

export const LaneLocalizerNode = makeSignalNode({
  type: "laneLocalizer", title: <>&#127919; Lane Localizer</>, accent: "blue",
  fields: LANE_LOCALIZER_FIELDS, outputs: [],
  hint: "Pulls the odometry back onto the lane the cameras see: the map route is the lane centre line, so the BEV lane offset and heading say where the car really is across the route. Only sideways and heading errors are corrected — distance along the lane stays odometry. Set QCar Odometry's output to /odom_raw; this publishes /odom_est, so the Odometry & Drift widget shows the corrected estimate. Turn 'Correct with the lane' off live to compare.",
  info: (v) => <><code>{v.odomInTopic}</code> + <code>{v.obsTopic}</code> &rarr; <code>{v.odomOutTopic}</code></>,
});

export const BEV_CALIBRATION_FIELDS = [
  { key: "nodeName", label: "Node name",                  def: "bev_calibration" },
  { key: "bevNode",  label: "Surround BEV node to tune",  def: "surround_bev" },
  { key: "laneNode", label: "BEV Lane node to tune",      def: "bev_lane" },
  { key: "obsTopic", label: "Lane observation (readout)", def: "/lane_obs" },
];

export const BevCalibrationNode = makeSignalNode({
  type: "bevCalibration", title: <>&#128295; Camera &amp; Lane Calibration</>, accent: "orange",
  fields: BEV_CALIBRATION_FIELDS, outputs: [],
  hint: "Keyboard tool for the QCar terminal: retunes the running Surround BEV (each camera's tilt and yaw, height, focal length, range) and BEV Lane Detection (white/yellow paint thresholds, lane width) live. Park the car centred and straight in a straight lane and watch /bev/view: the dashed guides must lie on the lane edges. TAB switches page, s saves a params file, q prints what to put in the blocks. Nothing moves.",
  info: (v) => <>tunes <code>/{v.bevNode}</code> + <code>/{v.laneNode}</code></>,
});
