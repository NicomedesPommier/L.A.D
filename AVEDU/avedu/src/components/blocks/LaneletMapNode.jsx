import React from "react";
import makeSignalNode from "./components/SignalNode";

// Lanelet2 Map — open a map, plan lane-correct routes on it
// (generator: ros2-helpers/lanelet_map.js; server: lad_maps ROS package).
export const LANELET_MAP_FIELDS = [
  { key: "nodeName",            label: "Node name",                       def: "lanelet2_map_server" },
  { key: "mapYaml",             label: "Map name (yours or shared, e.g. my_city, sdcs_city)", def: "sdcs_city" },
  { key: "headingToleranceDeg", label: "Lane heading tolerance (°)",      def: 60, type: "number", step: "5" },
  { key: "maxSnapDistance",     label: "Max distance to a lane (m)",      def: 0.6, type: "number", step: "0.1" },
  { key: "pathStep",            label: "Path point spacing (m)",          def: 0.05, type: "number", step: "0.01" },
  { key: "goalTag",             label: "Node-id tag (for Go To)",         def: "sdcs_to" },
  { key: "showLaneletIds",      label: "Show lanelet ids",                def: false, type: "bool" },
  { key: "routeGoals",          label: "Plan routes (off when using Nav2 Planner)", def: true, type: "bool" },
  { key: "publishGrid",         label: "Publish occupancy grid for Nav2", def: true, type: "bool" },
];

export default makeSignalNode({
  type: "laneletMap",
  title: <>&#128506; Lanelet2 Map</>,
  accent: "blue",
  fields: LANELET_MAP_FIELDS,
  outputs: [],
  hint: "Opens a Lanelet2 HD map and routes the car along real lanes to a goal (🎯 Set Goal in the sim, or a Go To block). Publishes /planned_path for any follower block.",
  info: (v) => <>Map <code>{v.mapYaml}</code> &rarr; <code>/planned_path</code> · <code>/lanelet_map/markers</code></>,
});
