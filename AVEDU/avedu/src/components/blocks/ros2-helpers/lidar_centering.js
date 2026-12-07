// =============================================================================
// lidar_centering.js
// Generator for the `lidarCentering` RosFlow node (one ROS 2 code → one file).
//
// Keeps the car centred between the walls/curbs on its left and right using
// the LIDAR. It publishes a steering ERROR (not a command), so it plugs into
// any follower's `correction` input next to Lane Detection:
//   error = (d_right − d_left) / (d_right + d_left)   ∈ [−1, 1]
//   + = more room on the right → the target is to the RIGHT (same sign
//   convention as Lane Detection's /lane_center).
// With `require_both` (default) it publishes nothing unless BOTH sides see a
// wall within max_range, so in open areas the follower's correction times out
// and the planned path is followed alone.
// =============================================================================

import {
  pascalCase, enforceWorkspace,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

export function generateLidarCenteringCode(d) {
  if (!d) return "";

  const {
    nodeName    = "lidar_centering",
    scanTopic   = "/scan",
    errorTopic  = "/lidar_centering/error",
    sectorHalfWidth = 30,
    maxRange    = 1.5,
    requireBoth = true,
    canvasId,
  } = d;

  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const nsScan  = enforceWorkspace(scanTopic, ctx);
  const nsError = enforceWorkspace(errorTopic, ctx);
  const className = pascalCase(nodeName);
  const num = (v, def) => (Number.isFinite(parseFloat(v)) ? parseFloat(v) : def).toFixed(3);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# LIDAR Centering — steering error from the left/right wall distances
# Scan in  : ${scanTopic}  (sensor_msgs/LaserScan)
# Error out: ${errorTopic}  (Float32 in [-1, 1], + = target RIGHT)
# Wire the block into a follower's 'correction' input.
# =============================================================================

import math
import rclpy
from rclpy.node import Node
${LIVE_PARAMS_IMPORT_PY}
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('scan_topic',        '${nsScan}')
        self.declare_parameter('error_topic',       '${nsError}')
        # Sectors centred on +90° (left) and -90° (right), ± this half width.
        self.declare_parameter('sector_half_width', ${num(sectorHalfWidth, 30)})   # deg
        self.declare_parameter('max_range',         ${num(maxRange, 1.5)})         # m
        self.declare_parameter('require_both',      ${requireBoth ? "True" : "False"})

        gp = lambda n: self.get_parameter(n).value
        self._half = math.radians(float(gp('sector_half_width')))
        self._max_range = float(gp('max_range'))
        self._require_both = bool(gp('require_both'))
${liveParamsInitPy({
    sector_half_width: ["'_half'", "lambda v: math.radians(float(v))"],
    max_range:         ["'_max_range'", "float"],
    require_both:      ["'_require_both'", "bool"],
  })}

        self._pub = self.create_publisher(Float32, gp('error_topic'), 10)
        self.create_subscription(LaserScan, gp('scan_topic'), self._scan_cb, 10)

        self.get_logger().info(
            f'LIDAR centering ready — scan: {gp("scan_topic")} | error: {gp("error_topic")}')

    def _side_distance(self, msg, centre):
        # Mean of the valid returns within the sector; None if no wall in range.
        vals = []
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            diff = math.atan2(math.sin(a - centre), math.cos(a - centre))
            if abs(diff) <= self._half and math.isfinite(r) and msg.range_min <= r <= self._max_range:
                vals.append(r)
        return sum(vals) / len(vals) if vals else None

    def _scan_cb(self, msg):
        d_left = self._side_distance(msg, math.pi / 2)
        d_right = self._side_distance(msg, -math.pi / 2)

        if d_left is None or d_right is None:
            if self._require_both:
                return   # not in a corridor: publish nothing → correction times out
            d_left = d_left if d_left is not None else self._max_range
            d_right = d_right if d_right is not None else self._max_range

        error = (d_right - d_left) / max(d_right + d_left, 1e-3)
        out = Float32()
        out.data = float(max(-1.0, min(1.0, error)))
        self._pub.publish(out)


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
