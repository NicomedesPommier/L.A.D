import React from "react";
import makeSignalNode from "./components/SignalNode";

// LIDAR Centering — publishes a steering ERROR for a follower's `correction`
// input (generator: ros2-helpers/lidar_centering.js).
export const LIDAR_CENTERING_FIELDS = [
  { key: "nodeName",        label: "Node name",                 def: "lidar_centering" },
  { key: "scanTopic",       label: "Scan topic",                def: "/scan" },
  { key: "errorTopic",      label: "Error topic (Float32)",     def: "/lidar_centering/error" },
  { key: "sectorHalfWidth", label: "Side sector half-width (°)", def: 30, type: "number", step: "5" },
  { key: "maxRange",        label: "Max wall range (m)",        def: 1.5, type: "number", step: "0.1" },
  { key: "requireBoth",     label: "Only with walls on both sides", def: true, type: "bool" },
];

export default makeSignalNode({
  type: "lidarCentering",
  title: <>&#8596; LIDAR Centering</>,
  accent: "blue",
  fields: LIDAR_CENTERING_FIELDS,
  outputs: [
    { id: "error", label: "error", color: "blue", title: "Steering error → follower 'correction' (direct or via a PID)" },
  ],
  hint: <>error = (d<sub>right</sub> − d<sub>left</sub>) / (d<sub>right</sub> + d<sub>left</sub>) — + means more room on the right.</>,
  info: (v) => <>Subscribes <code>{v.scanTopic}</code> &rarr; error <code>{v.errorTopic}</code> (Float32, −1..1)</>,
});
