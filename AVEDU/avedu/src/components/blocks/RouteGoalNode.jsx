import React from "react";
import makeSignalNode from "./components/SignalNode";

// Go To — send a goal to the Lanelet2 Map node (generator: ros2-helpers/route_goal.js).
export const ROUTE_GOAL_FIELDS = [
  { key: "nodeName",   label: "Node name",              def: "go_to_goal" },
  { key: "goalMode",   label: "Goal",                   def: "node", type: "select",
    options: [{ value: "node", label: "Map node id" }, { value: "pose", label: "Pose (x, y, yaw)" }] },
  { key: "goalNode",   label: "Map node id or parking (SDCS: 0–23, P1–P7)", def: "10" },
  { key: "goalX",      label: "x (m)",                  def: 0.0, type: "number", step: "0.1" },
  { key: "goalY",      label: "y (m)",                  def: 0.0, type: "number", step: "0.1" },
  { key: "goalYawDeg", label: "Arrival heading (°)",    def: 0, type: "number", step: "15" },
];

export default makeSignalNode({
  type: "routeGoal",
  title: <>&#127919; Go To</>,
  accent: "purple",
  fields: ROUTE_GOAL_FIELDS,
  outputs: [],
  hint: "Sends a goal to the Lanelet2 Map node and retries until a route exists. Change the goal live from the Params widget to re-route while driving.",
  info: (v) => (v.goalMode === "pose"
    ? <>Pose ({v.goalX}, {v.goalY}, {v.goalYawDeg}°) &rarr; <code>/goal_pose</code></>
    : <>Node <code>{v.goalNode}</code> &rarr; <code>/goal_node</code></>),
});
