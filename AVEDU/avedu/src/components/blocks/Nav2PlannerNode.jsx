import React from "react";
import makeSignalNode from "./components/SignalNode";

// Nav2 Planner — goal → Nav2 Smac Hybrid-A* on the lanelet grid → /planned_path
// (generator: ros2-helpers/nav2_planner.js). Docs: LANELET2_NAV2_INTEGRATION.md Phase 4.
export const NAV2_PLANNER_FIELDS = [
  { key: "nodeName",  label: "Node name",                def: "nav2_planner" },
  { key: "goalTopic", label: "Goal in (PoseStamped)",    def: "/goal_pose" },
  { key: "pathTopic", label: "Path out (for the Route Tracker)", def: "/planned_path" },
  { key: "plannerId", label: "Nav2 planner id",          def: "GridBased" },
];

export default makeSignalNode({
  type: "nav2Planner",
  title: <>&#129517; Nav2 Planner</>,
  accent: "purple",
  fields: NAV2_PLANNER_FIELDS,
  outputs: [],
  hint: "Nav2 plans (Smac Hybrid-A*, car turning limits) on the Lanelet2 map grid and your Route Tracker + controllers drive it. Needs: Lanelet2 Map with Plan routes OFF, and in a terminal: ros2 launch qcar_bringup nav2_lanelet.launch.py sim_ns:=<your /ws_… namespace>",
  info: (v) => <><code>{v.goalTopic}</code> &rarr; Nav2 &rarr; <code>{v.pathTopic}</code></>,
});
