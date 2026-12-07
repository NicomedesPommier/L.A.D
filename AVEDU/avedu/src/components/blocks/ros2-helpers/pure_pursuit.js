// =============================================================================
// pure_pursuit.js
// Generator for the `purePursuit` RosFlow node (one ROS 2 code → one file).
//
// The Pure Pursuit block has two roles:
//   • `steering` output → wire it into a follower's `steering` input (e.g. SDCS
//     Roadmap); only its lookahead is used there.
//   • `code` output     → a standalone closed-loop follower of a nav_msgs/Path
//     (Map Creator waypoints on /planned_path), in the spirit of Quanser's
//     vehicle_control.py: pose from /odom, steering toward a lookahead point,
//     geometry_msgs/Twist on /cmd_vel.
// The standalone follower takes the same inputs as every follower block
// (speed ctrl, v_ref, goal tolerance, stop) — see path_follower.js.
//
// Frame note: the simulator publishes pose + path in a single consistent 2-D
// world frame (x forward at θ=0, θ = yaw about +Z), so plain planar pure-pursuit
// math applies directly. angular.z is published as a YAW RATE (= v·curvature),
// matching the sim's cmd_vel model.
// =============================================================================

import { pascalCase, enforceWorkspace } from "./utils";
import {
  followerSettings,
  followerHeaderLines,
  followerClassPython,
  FOLLOWER_IMPORTS_PY,
  FOLLOWER_HELPERS_PY,
} from "./path_follower";

export function generatePurePursuitCode(d, inputs = {}) {
  if (!d) return "";

  const {
    nodeName     = "pure_pursuit",
    odomTopic    = "/odom",
    pathTopic    = "/planned_path",
    cmdVelTopic  = "/cmd_vel",
  } = d;

  // This block IS the steering law — anything on a `steering` input is ignored.
  const settings = followerSettings(
    d,
    { ...inputs, steering: null },
    { steering: { mode: "pure_pursuit" }, lookahead: 0.6 }
  );
  const { ctx } = settings;
  const nsOdom = enforceWorkspace(odomTopic, ctx);
  const nsPath = enforceWorkspace(pathTopic, ctx);
  const nsCmd  = enforceWorkspace(cmdVelTopic, ctx);

  const className = pascalCase(nodeName);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Pure Pursuit Path Follower
# Pose  ← ${odomTopic}        (nav_msgs/Odometry)
# Path  ← ${pathTopic}  (nav_msgs/Path)
# Drive → ${cmdVelTopic}      (geometry_msgs/Twist)
${followerHeaderLines(settings)}
# Every tuning value is a ROS parameter, so a launch file can override it.
# =============================================================================

import math

${FOLLOWER_IMPORTS_PY}


${FOLLOWER_HELPERS_PY}


${followerClassPython({ className, nodeName, nsOdom, nsPath, nsCmd, settings, pathMode: "topic" })}

def main(args=None):
    rclpy.init(args=args)
    node = ${className}()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
