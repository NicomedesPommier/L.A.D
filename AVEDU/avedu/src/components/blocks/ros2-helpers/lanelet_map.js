// =============================================================================
// lanelet_map.js
// Generator for the `laneletMap` RosFlow node ("Lanelet2 Map").
//
// Opens a Lanelet2 map and plans lane-correct routes on it. The heavy lifting
// lives in the pre-installed `lad_maps` ROS package (qcar_docker/qcar/rosws/
// src/lad_maps); the generated node is a thin wrapper that starts
// lad_maps.Lanelet2MapServer with this canvas's namespace and the chosen map,
// so it runs like any other block (ros2 run / launch file) and stays tunable
// from the Params widget.
//
//   in   <ns>/odom, <ns>/goal_pose (sim "Set Goal" click), <ns>/goal_node
//   out  <ns>/planned_path  → any follower block (Pure Pursuit, SDCS…)
//        <ns>/lanelet_map/markers → drawn in the sim
//        <ns>/route_info (JSON)
// See docs/LANELET2_NAV2_INTEGRATION.md (Phase 2).
// =============================================================================

import { workspaceName } from "./utils";

const num = (v, def) => {
  const n = parseFloat(v);
  return (Number.isFinite(n) ? n : def).toFixed(3);
};
const pyStr = (s) => `'${String(s).replace(/\\/g, "\\\\").replace(/'/g, "\\'")}'`;

export function generateLaneletMapCode(d) {
  if (!d) return "";
  const {
    nodeName            = "lanelet2_map_server",
    mapYaml             = "sdcs_city",   // a name is enough — lad_maps.map_io.resolve_map_yaml finds it
    headingToleranceDeg = 60,
    maxSnapDistance     = 0.6,
    pathStep            = 0.05,
    goalTag             = "sdcs_to",
    showLaneletIds      = false,
    routeGoals          = true,    // false: only serve the map (use with the Nav2 Planner block)
    publishGrid         = true,    // occupancy grid on <ns>/map for Nav2
    canvasId,
  } = d;

  // Same namespace rule as enforceWorkspace(): none in QCar mode.
  const simNs = d?.isQCarMode ? "" : `/${workspaceName(canvasId)}`;

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Lanelet2 Map — open a map and plan routes on it
# Map      : ${mapYaml}
# Start    : ${simNs}/odom            (the car's pose)
# Goal     : ${simNs}/goal_pose       (click 🎯 Set Goal in the simulator)
#            ${simNs}/goal_node       (std_msgs/String, e.g. "10")
# Route  → : ${simNs}/planned_path    (nav_msgs/Path — wire a follower to it)
# Map    → : ${simNs}/lanelet_map/markers · ${simNs}/map (OccupancyGrid for Nav2)
#
# The map server itself is the lad_maps package (installed in the container):
#   lad_maps/routing.py — lane matching + Lanelet2 routing, worth reading!
# =============================================================================

import rclpy
from lad_maps.lanelet2_map_server import Lanelet2MapServer

# Launch-file / --ros-args parameters still override these.
DEFAULTS = {
    'map_yaml': ${pyStr(mapYaml)},
    'sim_ns': ${pyStr(simNs)},
    'heading_tolerance_deg': ${num(headingToleranceDeg, 60)},
    'max_snap_distance': ${num(maxSnapDistance, 0.6)},
    'path_step': ${num(pathStep, 0.05)},
    'goal_tag': ${pyStr(goalTag)},
    'show_lanelet_ids': ${showLaneletIds === true || showLaneletIds === "true" ? "True" : "False"},
    'route_goals': ${routeGoals === false || routeGoals === "false" ? "False" : "True"},
    'publish_grid': ${publishGrid === false || publishGrid === "false" ? "False" : "True"},
}


def main(args=None):
    rclpy.init(args=args)
    node = Lanelet2MapServer('${nodeName}', defaults=DEFAULTS)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
