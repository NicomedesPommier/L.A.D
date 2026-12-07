import React from "react";
import makeSignalNode from "./components/SignalNode";
import { PARK_STYLES } from "./ros2-helpers/park";

// Park — Go To "P3" drives the lane route to the stall (or its lot entrance), then
// Nav2's Reeds-Shepp "Parking" planner plans the manoeuvre into the stall and the
// Route Tracker + controllers drive it, reversing where needed
// (generator: ros2-helpers/park.js). Docs: LANELET2_NAV2_INTEGRATION.md Phase 4b.
const STYLE_LABELS = {
  auto: "auto (perpendicular → back in, angled → nose in)",
  nose_in: "nose in",
  back_in: "back in",
};

export const PARK_FIELDS = [
  { key: "nodeName",  label: "Node name",       def: "park" },
  { key: "spot",      label: "Stall (live param 'spot', e.g. P3)", def: "" },
  { key: "park",      label: "Park at launch (live param 'park')", def: false, type: "bool" },
  { key: "style",     label: "Style (live)",    def: "auto", type: "select",
    options: PARK_STYLES.map((s) => ({ value: s, label: STYLE_LABELS[s] || s })) },
  { key: "plannerId", label: "Nav2 planner id", def: "Parking" },
  { key: "maxPasses", label: "Max manoeuvres (corrections)", def: 3, type: "number", step: "1" },
  { key: "posTol",    label: "Centre tolerance (m)",          def: 0.05, type: "number", step: "0.01" },
  { key: "yawTolDeg", label: "Heading tolerance (°)",         def: 12, type: "number", step: "1" },
];

export default makeSignalNode({
  type: "parkCar",
  title: <>&#127359; Park</>,
  accent: "purple",
  fields: PARK_FIELDS,
  outputs: [],
  hint: "In the ROS Params widget set spot = P3 and park = true (or send P3 with Go To): the car drives there on the lanes, then this node plans the way INTO the stall (forward and reverse) and the Route Tracker drives it. Needs the driving stack (Route Tracker + Steering + Speed Reference + Speed Controller + Vehicle Interface) and, in a terminal: ros2 launch qcar_bringup nav2_lanelet.launch.py sim_ns:=<your /ws_… namespace>",
  info: (v) => <>{v.spot ? <>park in <b>{v.spot}</b> </> : "Go To stall "}&rarr; Nav2 <code>{v.plannerId}</code> &rarr; <code>/planned_path</code> · {v.style}</>,
});
