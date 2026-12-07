// =============================================================================
// route_tracker.js
// Generator for the `routeTracker` RosFlow node ("Route Tracker").
//
// First stage of the modular driving stack (docs/LANELET2_NAV2_INTEGRATION.md,
// Phase 4). It turns "where is the car" + "where should it go" into the
// numbers every controller needs, ONCE, so the controllers stay tiny and
// swappable:
//
//   /planned_path (nav_msgs/Path) ─┐
//   /odom (nav_msgs/Odometry) ─────┼─▶ Route Tracker ─▶ /tracking  (std_msgs/String JSON, 20 Hz)
//   /route_annotations (JSON) ─────┘                  ─▶ /tracking/cte (Float32, for plots)
//
// /tracking contract (all metres / radians, map frame unless noted):
//   s, length, remaining   progress along the path
//   x, y, yaw, v           car pose + speed (differentiated from /odom poses)
//   cte                    lateral offset of the car from the path, + = car LEFT of it
//   cte_front              same, measured at the front axle (Stanley)
//   heading_error          path heading − car heading, wrapped (+ = path turns left)
//   curvature              path curvature at s (1/m, + = left turn)
//   lookahead              { x, y, x_car, y_car, distance } point `ld` ahead on the path
//                          (x_car forward / y_car left in the car frame) — pure pursuit
//   speed_limit            m/s from the map at s, or null
//   limits_ahead           [{ distance, value }] speed limits starting within 3 m ahead
//   stop                   next stop line ahead: { kind, distance, lanelet } or null
//   goal_reached           remaining < goal_tolerance
//   direction              +1 forward / −1 reverse on this stretch of path
//   cusp                   { distance } to the next change of direction, or null
//
// REVERSE: a path pose whose heading points AGAINST the path's direction of
// travel marks a reverse stretch (Nav2's convention — Smac Reeds-Shepp parking
// paths come out like that; Lanelet2 routes are always forward). Every error
// above is computed against the car's TRAVEL heading (its heading + 180° when
// reversing), so the steering laws keep their usual form; the Steering
// Controller mirrors δ for reverse. The tracker never skips past a cusp before
// the car has actually reached it (the path folds back on itself there).
// =============================================================================

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

export function generateRouteTrackerCode(d) {
  if (!d) return "";
  const {
    nodeName        = "route_tracker",
    pathTopic       = "/planned_path",
    odomTopic       = "/odom",
    annotationTopic = "/route_annotations",
    trackingTopic   = "/tracking",
    lookaheadMin    = 0.35,
    lookaheadGain   = 0.6,
    wheelbase       = 0.26,
    goalTolerance   = 0.05,
    rateHz          = 20,
    canvasId,
  } = d;
  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const t = (x) => enforceWorkspace(x, ctx);
  const className = pascalCase(nodeName);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Route Tracker — path + pose → errors every controller needs
# In  : ${pathTopic} (Path) · ${odomTopic} (Odometry) · ${annotationTopic} (JSON)
# Out : ${trackingTopic} (String JSON) · ${trackingTopic}/cte (Float32)
# Lookahead distance = max(${lookaheadMin}, ${lookaheadGain} · v)  (pure pursuit)
# =============================================================================

import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
${LIVE_PARAMS_IMPORT_PY}
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32, String


${LIVE_PARAMS_HELPER_PY}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('path_topic',       '${t(pathTopic)}')
        self.declare_parameter('odom_topic',       '${t(odomTopic)}')
        self.declare_parameter('annotation_topic', '${t(annotationTopic)}')
        self.declare_parameter('tracking_topic',   '${t(trackingTopic)}')
        self.declare_parameter('lookahead_min',    ${pyFloat(lookaheadMin, 0.35)})   # m
        self.declare_parameter('lookahead_gain',   ${pyFloat(lookaheadGain, 0.6)})   # s  (ld = gain · v)
        self.declare_parameter('wheelbase',        ${pyFloat(wheelbase, 0.26)})      # m
        self.declare_parameter('goal_tolerance',   ${pyFloat(goalTolerance, 0.05)})  # m
        self.declare_parameter('rate_hz',          ${pyFloat(rateHz, 20)})

        gp = lambda n: self.get_parameter(n).value
        self._ld_min, self._ld_gain = float(gp('lookahead_min')), float(gp('lookahead_gain'))
        self._L, self._goal_tol = float(gp('wheelbase')), float(gp('goal_tolerance'))

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Path, gp('path_topic'), self._path_cb, latched)
        self.create_subscription(String, gp('annotation_topic'), self._ann_cb, latched)
        self.create_subscription(Odometry, gp('odom_topic'), self._odom_cb, 10)
        self._pub = self.create_publisher(String, gp('tracking_topic'), 10)
        self._pub_cte = self.create_publisher(Float32, gp('tracking_topic') + '/cte', 10)

        self._pts, self._s = [], []      # path points (x, y) + cumulative arc length
        self._dirs, self._cusps = [], [] # per-segment direction (+1/−1), indices where it flips
        self._ann = {'lanelets': [], 'stops': []}
        self._idx = 0                    # monotonic progress (never jumps back to an earlier lap)
        self._floor = 0                  # last cusp passed — never project before it again
        self._pose = None                # (x, y, yaw)
        self._v, self._last = 0.0, None  # speed from pose differences
        self.create_timer(1.0 / max(1.0, float(gp('rate_hz'))), self._tick)

${liveParamsInitPy({
    lookahead_min:  ["'_ld_min'",   "float"],
    lookahead_gain: ["'_ld_gain'",  "float"],
    wheelbase:      ["'_L'",        "float"],
    goal_tolerance: ["'_goal_tol'", "float"],
  })}

    # ── inputs ────────────────────────────────────────────────────────────────
    def _path_cb(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        s = [0.0]
        for a, b in zip(pts[:-1], pts[1:]):
            s.append(s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        # Direction of each segment: pose heading along (+1) or against (−1) travel.
        dirs = []
        for i in range(len(pts) - 1):
            (x0, y0), (x1, y1) = pts[i], pts[i + 1]
            if math.hypot(x1 - x0, y1 - y0) < 1e-6:
                dirs.append(dirs[-1] if dirs else 1)
                continue
            q = msg.poses[i].pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            dirs.append(1 if math.cos(yaw - math.atan2(y1 - y0, x1 - x0)) >= 0 else -1)
        self._dirs = dirs
        self._cusps = [i for i in range(1, len(dirs)) if dirs[i] != dirs[i - 1]]
        self._pts, self._s, self._idx, self._floor = pts, s, 0, 0
        rev = sum(s[i + 1] - s[i] for i, d in enumerate(dirs) if d < 0)
        self.get_logger().info(f'New path: {len(pts)} points, {s[-1] if s else 0:.2f} m'
                               + (f' ({rev:.2f} m in reverse, {len(self._cusps)} direction change(s))' if rev else ''))

    def _ann_cb(self, msg):
        try:
            self._ann = json.loads(msg.data)
        except ValueError:
            pass

    def _odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._last is not None:
            dt = now - self._last[2]
            if dt > 1e-3:
                v = math.hypot(p.x - self._last[0], p.y - self._last[1]) / dt
                # sign: moving backwards relative to the heading → negative
                if (p.x - self._last[0]) * math.cos(yaw) + (p.y - self._last[1]) * math.sin(yaw) < 0:
                    v = -v
                self._v = 0.7 * self._v + 0.3 * v
        self._last = (p.x, p.y, now)
        self._pose = (p.x, p.y, yaw)

    # ── geometry ──────────────────────────────────────────────────────────────
    def _project(self, x, y, lo, hi):
        """Closest point on segments [lo, hi) → (s, index, signed lateral, seg heading)."""
        best = None
        for i in range(max(0, lo), min(len(self._pts) - 1, hi)):
            (x0, y0), (x1, y1) = self._pts[i], self._pts[i + 1]
            dx, dy = x1 - x0, y1 - y0
            L2 = dx * dx + dy * dy or 1e-12
            u = min(1.0, max(0.0, ((x - x0) * dx + (y - y0) * dy) / L2))
            cx, cy = x0 + u * dx, y0 + u * dy
            d = math.hypot(x - cx, y - cy)
            if best is None or d < best[0]:
                side = dx * (y - y0) - dy * (x - x0)          # > 0: point LEFT of the segment
                best = (d, self._s[i] + u * math.sqrt(L2), i, math.copysign(d, side), math.atan2(dy, dx))
        return best

    def _point_at(self, s):
        s = min(max(s, 0.0), self._s[-1])
        i = max(0, min(len(self._s) - 2, next((k for k in range(self._idx, len(self._s) - 1) if self._s[k + 1] >= s), len(self._s) - 2)))
        seg = self._s[i + 1] - self._s[i] or 1e-9
        u = (s - self._s[i]) / seg
        (x0, y0), (x1, y1) = self._pts[i], self._pts[i + 1]
        return x0 + u * (x1 - x0), y0 + u * (y1 - y0), math.atan2(y1 - y0, x1 - x0)

    def _curvature(self, s, h=0.1):
        _, _, a = self._point_at(s - h)
        _, _, b = self._point_at(s + h)
        return wrap(b - a) / (2 * h)

    # ── main loop ─────────────────────────────────────────────────────────────
    def _tick(self):
        if self._pose is None or len(self._pts) < 2:
            return
        x, y, yaw = self._pose
        # Next direction change: never search (or look ahead) past it until the
        # car has reached it — the path folds back on itself at a cusp.
        nc = next((c for c in self._cusps if c > self._idx), None)
        hi = self._idx + 60 if nc is None else min(self._idx + 60, nc)
        # Search a window ahead of the last progress index (handles loops / crossings).
        lo = max(self._floor, self._idx - 2)   # a passed cusp is a wall: the next stretch
        hit = self._project(x, y, lo, hi)      # overlaps the previous one (parallel parking)
        if hit is None:
            return
        _, s, self._idx, cte, _ = hit
        if nc is not None and s >= self._s[nc] - 0.03:
            # Arrived at the cusp: continue on the next stretch (other direction).
            self._idx = self._floor = nc
            nxt = self._project(x, y, nc, nc + 60)
            if nxt is not None:
                _, s, self._idx, cte, _ = nxt
            nc = next((c for c in self._cusps if c > self._idx), None)
        direction = self._dirs[min(self._idx, len(self._dirs) - 1)] if self._dirs else 1
        travel = yaw if direction > 0 else wrap(yaw + math.pi)   # heading the car moves along
        fx, fy = x + self._L * math.cos(travel), y + self._L * math.sin(travel)
        hit_f = self._project(fx, fy, max(self._floor, self._idx - 2), self._idx + 80 if nc is None else min(self._idx + 80, nc))
        cte_front = hit_f[3] if hit_f else cte
        _, _, path_yaw = self._point_at(s)
        length = self._s[-1]

        ld = max(self._ld_min, self._ld_gain * abs(self._v))
        # Near the end (or a cusp) the lookahead runs on along the final tangent
        # instead of stopping at the last point — otherwise the car only aims at
        # the point and arrives crooked (parking).
        s_end = length if nc is None else self._s[nc]
        lx, ly, end_yaw = self._point_at(min(s + ld, s_end))
        over = s + ld - s_end
        if over > 0:
            lx, ly = lx + over * math.cos(end_yaw), ly + over * math.sin(end_yaw)
        dx, dy = lx - x, ly - y
        c, sn = math.cos(travel), math.sin(travel)

        limit = next((l['speed_limit'] for l in self._ann.get('lanelets', [])
                      if l['s0'] - 1e-6 <= s <= l['s1'] + 1e-6), None)
        ahead = [{'distance': round(l['s0'] - s, 3), 'value': l['speed_limit']}
                 for l in self._ann.get('lanelets', [])
                 if l['speed_limit'] and s < l['s0'] < s + 3.0]
        nxt = next((st for st in self._ann.get('stops', []) if st['s'] > s - 0.05), None)
        stop = None if nxt is None else {'kind': nxt['kind'], 'distance': round(nxt['s'] - s, 3), 'lanelet': nxt['lanelet']}

        out = {
            's': round(s, 3), 'length': round(length, 3), 'remaining': round(length - s, 3),
            'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 4), 'v': round(self._v, 3),
            'cte': round(cte, 4), 'cte_front': round(cte_front, 4),
            'heading_error': round(wrap(path_yaw - travel), 4),
            'curvature': round(self._curvature(s), 4),
            'lookahead': {'x': round(lx, 3), 'y': round(ly, 3),
                          'x_car': round(c * dx + sn * dy, 4), 'y_car': round(-sn * dx + c * dy, 4),
                          'distance': round(math.hypot(dx, dy), 4)},
            'speed_limit': limit, 'limits_ahead': ahead, 'stop': stop,
            'goal_reached': (length - s) < self._goal_tol,
            'direction': direction,
            'cusp': None if nc is None else {'distance': round(self._s[nc] - s, 3)},
        }
        self._pub.publish(String(data=json.dumps(out)))
        self._pub_cte.publish(Float32(data=float(cte)))


def main(args=None):
    rclpy.init(args=args)
    node = ${className}()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C or SIGTERM (launch / docker stop)
        pass
    except Exception:
        if rclpy.ok():
            raise   # a real error while driving — show it
        # else: SIGTERM raced the executor during shutdown; nothing to report
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
