import React from "react";
import makeSignalNode from "./components/SignalNode";
import { STEERING_ALGORITHMS } from "./ros2-helpers/steering_controller";
import { SPEED_SOURCES, LIGHT_SOURCES } from "./ros2-helpers/speed_reference";
import { SPEED_ALGORITHMS } from "./ros2-helpers/speed_controller";
import { ODOM_YAW_SOURCES } from "./ros2-helpers/qcar_odometry";
import { SDCS_SPAWN } from "../../config/sdcsMat";

// Modular driving stack (docs/LANELET2_NAV2_INTEGRATION.md, Phase 4). Each block
// is ONE ROS node; they talk over fixed topics, so put them all in one launch
// file and swap any one of them without touching the others:
//
//   /planned_path → Route Tracker → /tracking ─┬─▶ Steering Controller → /steer_cmd ─┐
//                                              └─▶ Speed Reference → /speed_ref        ├─▶ Vehicle Interface → /cmd_vel
//                                                   → Speed Controller → /speed_cmd ───┘
// Generators: ros2-helpers/{route_tracker,steering_controller,speed_reference,
// speed_controller,vehicle_interface}.js

const opts = (list) => list.map((v) => ({ value: v, label: v }));

export const ROUTE_TRACKER_FIELDS = [
  { key: "nodeName",      label: "Node name",                       def: "route_tracker" },
  { key: "pathTopic",     label: "Path in (nav_msgs/Path)",         def: "/planned_path" },
  { key: "odomTopic",     label: "Odometry in",                     def: "/odom" },
  { key: "trackingTopic", label: "Tracking out (JSON)",             def: "/tracking" },
  { key: "lookaheadMin",  label: "Min lookahead (m)",               def: 0.35, type: "number", step: "0.05" },
  { key: "lookaheadGain", label: "Lookahead gain (s, ld = gain·v)", def: 0.6, type: "number", step: "0.1" },
  { key: "wheelbase",     label: "Wheelbase (m)",                   def: 0.26, type: "number", step: "0.01" },
  { key: "goalTolerance", label: "Goal tolerance (m)",              def: 0.15, type: "number", step: "0.05" },
];

export const STEERING_CONTROLLER_FIELDS = [
  { key: "nodeName",    label: "Node name",               def: "steering_controller" },
  { key: "algorithm",   label: "Algorithm (live)",        def: "pure_pursuit", type: "select", options: opts(STEERING_ALGORITHMS) },
  { key: "maxSteer",    label: "Max steering (rad)",      def: 0.5, type: "number", step: "0.05" },
  { key: "wheelbase",   label: "Wheelbase (m)",           def: 0.26, type: "number", step: "0.01" },
  { key: "stanleyK",    label: "Stanley k",               def: 1.5, type: "number", step: "0.1" },
  { key: "stanleySoft", label: "Stanley softening (m/s)", def: 0.3, type: "number", step: "0.05" },
  { key: "pidKp",       label: "PID-CTE Kp",              def: 2.0, type: "number", step: "0.1" },
  { key: "pidKi",       label: "PID-CTE Ki",              def: 0.0, type: "number", step: "0.05" },
  { key: "pidKd",       label: "PID-CTE Kd",              def: 0.3, type: "number", step: "0.05" },
  { key: "headingGain", label: "PID-CTE heading gain",    def: 1.0, type: "number", step: "0.1" },
  { key: "feedforward", label: "PID-CTE curvature feed-forward", def: true, type: "bool" },
];

export const SPEED_REFERENCE_FIELDS = [
  { key: "nodeName",        label: "Node name",                           def: "speed_reference" },
  { key: "source",          label: "Speed source (live)",                 def: "fixed", type: "select", options: opts(SPEED_SOURCES) },
  { key: "vRef",            label: "v_ref (m/s)",                         def: 0.4, type: "number", step: "0.05" },
  { key: "refTopic",        label: "Ref topic (source = topic)",          def: "/v_ref" },
  { key: "obeySpeedLimits", label: "Obey map speed limits",               def: true, type: "bool" },
  { key: "curveLatAccel",   label: "Curve lateral accel (m/s², 0 = off)", def: 0.6, type: "number", step: "0.1" },
  { key: "brakeDecel",      label: "Braking (m/s²)",                      def: 0.5, type: "number", step: "0.1" },
  { key: "lightSource",     label: "Traffic lights from",                 def: "ground_truth", type: "select", options: opts(LIGHT_SOURCES) },
  { key: "detectorTopic",   label: "Detector state topic",                def: "/traffic_light/state" },
  { key: "stopSignWait",    label: "Stop sign wait (s)",                  def: 1.0, type: "number", step: "0.5" },
  { key: "stopAtGoal",      label: "Stop at the goal",                    def: true, type: "bool" },
];

export const SPEED_CONTROLLER_FIELDS = [
  { key: "nodeName",  label: "Node name",        def: "speed_controller" },
  { key: "odomTopic", label: "Odometry in",      def: "/odom" },
  { key: "algorithm", label: "Algorithm (live)", def: "pid", type: "select", options: opts(SPEED_ALGORITHMS) },
  { key: "kp",        label: "Kp",               def: 0.4, type: "number", step: "0.1" },
  { key: "ki",        label: "Ki",               def: 0.3, type: "number", step: "0.1" },
  { key: "kd",        label: "Kd",               def: 0.0, type: "number", step: "0.05" },
  { key: "vMax",      label: "Max speed (m/s)",  def: 1.0, type: "number", step: "0.1" },
  { key: "maxAccel",  label: "Max accel (m/s²)", def: 0.8, type: "number", step: "0.1" },
  { key: "maxDecel",  label: "Max decel (m/s²)", def: 1.5, type: "number", step: "0.1" },
  { key: "capAtRef",  label: "Never exceed the reference (governor)", def: true, type: "bool" },
];

export const VEHICLE_INTERFACE_FIELDS = [
  { key: "nodeName",    label: "Node name",                      def: "vehicle_interface" },
  { key: "cmdVelTopic", label: "cmd_vel out",                    def: "/cmd_vel" },
  { key: "stopTopics",  label: "Stop topics (Bool, comma-sep.)", def: "" },
  { key: "wheelbase",   label: "Wheelbase (m)",                  def: 0.26, type: "number", step: "0.01" },
  { key: "maxAngular",  label: "Max yaw rate (rad/s)",           def: 2.0, type: "number", step: "0.1" },
  { key: "steerOffset", label: "Steering offset (rad, QCar only, live)", def: 0.0, type: "number", step: "0.005" },
  { key: "timeout",     label: "Command timeout (s)",            def: 0.5, type: "number", step: "0.1" },
];

// Steering trim, by eye: holds a steering command while you nudge the offset
// from the keyboard in the QCar terminal. The value goes into the Vehicle
// Interface's "Steering offset". Generator: ros2-helpers/steering_calibration.js
export const STEERING_CALIBRATION_FIELDS = [
  { key: "nodeName",    label: "Node name",                    def: "steering_calibration" },
  { key: "offset",      label: "Start offset (rad)",           def: 0.0, type: "number", step: "0.005" },
  { key: "fineStep",    label: "Fine step a/d (rad)",          def: 0.005, type: "number", step: "0.001" },
  { key: "coarseStep",  label: "Coarse step A/D (rad)",        def: 0.02, type: "number", step: "0.005" },
  { key: "maxThrottle", label: "Max roll speed w/s (m/s)",     def: 0.2, type: "number", step: "0.05" },
];

export const SteeringCalibrationNode = makeSignalNode({
  type: "steeringCalibration", title: <>&#128295; Steering Calibration</>, accent: "orange",
  fields: STEERING_CALIBRATION_FIELDS, outputs: [],
  hint: "Find how many rad this QCar's wheels are off straight: run it in the QCar terminal, nudge the offset with a/d (A/D coarse) until the wheels look straight (w/s rolls slowly to check), q to quit — then put the value in the Vehicle Interface's Steering offset.",
  info: () => <><code>angle + offset</code> &rarr; <code>/qcar2_motor_speed_cmd</code></>,
});

// Odometry from the car's own sensors (encoder + gyro) → /odom_est. The
// simulator's Odometry widget chooses whether /odom (what the stack reads) is the
// sim car or this estimate, and shows the drift between them.
export const QCAR_ODOMETRY_FIELDS = [
  { key: "nodeName",   label: "Node name",                          def: "qcar_odometry" },
  { key: "odomTopic",  label: "Estimate out",                       def: "/odom_est" },
  { key: "yawSource",  label: "Turning from (live)",                def: "gyro", type: "select", options: opts(ODOM_YAW_SOURCES) },
  { key: "biasCalibS", label: "Gyro bias: measure at start (s, 0 = off)", def: 2.0, type: "number", step: "0.5" },
  { key: "gyroBias",   label: "Gyro bias if not measured (rad/s)",  def: 0.011, type: "number", step: "0.001" },
  { key: "speedScale", label: "Speed scale (real ÷ odom distance, live)", def: 1.0, type: "number", step: "0.01" },
  { key: "initX",      label: "Start x (m, map)",                   def: SDCS_SPAWN.x, type: "number", step: "0.01" },
  { key: "initY",      label: "Start y (m, map)",                   def: SDCS_SPAWN.y, type: "number", step: "0.01" },
  { key: "initYaw",    label: "Start yaw (rad)",                    def: SDCS_SPAWN.yaw, type: "number", step: "0.01" },
  { key: "wheelbase",  label: "Wheelbase (m, turning = command)",   def: 0.26, type: "number", step: "0.01" },
];

export const QCarOdometryNode = makeSignalNode({
  type: "qcarOdometry", title: <>&#128205; QCar Odometry</>, accent: "blue",
  fields: QCAR_ODOMETRY_FIELDS, outputs: [],
  hint: "Where the car thinks it is, from its own wheel encoder + gyro (/qcar2_joint, /qcar2_imu) — the same node in the simulator (simulated sensors with adjustable errors) and on the real QCar. Measures the gyro bias for 2 s at start — keep the car still. Publishes /odom_est; pick what the stack follows in the simulator's Odometry widget.",
  info: (v) => <><code>/qcar2_joint</code> + <code>/qcar2_imu</code> &rarr; <code>{v.odomTopic}</code></>,
});

export const RouteTrackerNode = makeSignalNode({
  type: "routeTracker", title: <>&#128207; Route Tracker</>, accent: "blue",
  fields: ROUTE_TRACKER_FIELDS, outputs: [],
  hint: "Path + car pose → cross-track error, heading error, curvature, lookahead point, map speed limit and next stop line on /tracking. Every controller reads it.",
  info: (v) => <><code>{v.pathTopic}</code> + <code>{v.odomTopic}</code> &rarr; <code>{v.trackingTopic}</code></>,
});

export const SteeringControllerNode = makeSignalNode({
  type: "steeringController", title: <>&#127919; Steering Controller</>, accent: "green",
  fields: STEERING_CONTROLLER_FIELDS, outputs: [],
  hint: "Switch 'algorithm' in the Params widget while driving to compare pure pursuit, Stanley and PID on cross-track error on the same route.",
  info: (v) => <><code>/tracking</code> &rarr; {v.algorithm} &rarr; <code>/steer_cmd</code> (rad)</>,
});

export const SpeedReferenceNode = makeSignalNode({
  type: "speedReference", title: <>&#128678; Speed Reference</>, accent: "amber",
  fields: SPEED_REFERENCE_FIELDS, outputs: [],
  hint: "How fast to go: v_ref, a topic, or the map speed limits — then slows for curves and stops at red lights, stop signs and the goal. Light state from the sim ground truth or your Traffic Light Detector.",
  info: (v) => <>{v.source} · lights: {v.lightSource} &rarr; <code>/speed_ref</code> + <code>/speed_ref/reason</code></>,
});

export const SpeedControllerNode = makeSignalNode({
  type: "speedController", title: <>&#9881; Speed Controller</>, accent: "orange",
  fields: SPEED_CONTROLLER_FIELDS, outputs: [],
  hint: "Tracks /speed_ref using the measured speed. open_loop or PID (feed-forward + PID with anti-windup), with accel limits.",
  info: (v) => <><code>/speed_ref</code> &rarr; {v.algorithm} &rarr; <code>/speed_cmd</code></>,
});

export const VehicleInterfaceNode = makeSignalNode({
  type: "vehicleInterface", title: <>&#128663; Vehicle Interface</>, accent: "red",
  fields: VEHICLE_INTERFACE_FIELDS, outputs: [],
  hint: "Steering angle + speed → /cmd_vel (Ackermann: ω = v·tan δ / L). Stops the car if any stop topic is True or a command goes stale. On a QCar canvas it also drives the real car (MotorCommands on /qcar2_motor_speed_cmd).",
  info: (v, data) => <><code>/steer_cmd</code> + <code>/speed_cmd</code> &rarr; <code>{v.cmdVelTopic}</code>{data?.isQCarMode && <> + <code>/qcar2_motor_speed_cmd</code></>}</>,
});
