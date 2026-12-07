// =============================================================================
// lane_localizer.js
// Generator for the `laneLocalizer` RosFlow node ("Lane Localizer").
//
// Dead reckoning (QCar Odometry) drifts; the lane paint doesn't. When the car is
// driving a map route, the route IS a lane centre line, so the camera's "I am
// 3 cm left of my lane centre, pointing 2° right" says exactly where the car is
// across the route — and the odometry can be pulled back there:
//
//   /odom_raw (QCar Odometry) ──┐
//   /lane_obs (BEV Lane) ───────┼─▶ Lane Localizer ─▶ /odom_est (nav_msgs/Odometry, map frame)
//   /planned_path (Lanelet2 Map)┘                   ─▶ /lane_localizer/status (JSON, 2 Hz)
//
// It keeps a correction T (map ← odometry, like AMCL's map→odom) and publishes
// pose = T ∘ odometry. On every valid lane observation, at the route point
// nearest the car:
//   predicted:  e = car's sideways offset from the route (+ left), h = yaw − route yaw
//   measured:   the camera's offset and heading
//   innovation  Δe = offset − e,  Δh = heading − h   (gated: bigger jumps are rejected)
//   correction  move the car Δe·gain_lateral sideways, turn it Δh·gain_heading
// Only the sideways and heading errors are observable from lane lines — the
// distance along the lane stays pure odometry (calibrate QCar Odometry's speed_scale).
//
// enabled (live) switches the correction off without restarting, to compare the
// drift with and without it in the simulator's Odometry & Drift widget.
// /initialpose resets the correction (QCar Odometry resets its pose too).
//
// LOST: when the camera keeps disagreeing with where the odometry thinks the car is
// (lost_after rejected observations in a row), the estimate can't be trusted any more —
// typically the car went further along the road than the odometry measured (lanes don't
// fix that) or it was placed away from the start pose. Then /lane_localizer/lost (Bool)
// turns True until an observation agrees again or the start is set; put that topic in
// the Vehicle Interface's stop topics and the car stops instead of driving on blind.
// =============================================================================

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

const bool = (v, def) => (v === undefined ? def : v === true || v === "true");

export function generateLaneLocalizerCode(d) {
  if (!d) return "";
  const {
    nodeName      = "lane_localizer",
    odomInTopic   = "/odom_raw",
    odomOutTopic  = "/odom_est",
    obsTopic      = "/lane_obs",
    pathTopic     = "/planned_path",
    statusTopic   = "/lane_localizer/status",
    lostTopic     = "/lane_localizer/lost",
    lostAfter     = 10,        // consecutive rejected lane observations (~1 s at 10 Hz); 0 = never
    enabled       = true,
    gainLateral   = 0.3,
    gainHeading   = 0.2,
    gateLateral   = 0.1,
    gateHeadingDeg = 20,
    minQuality    = 0.4,
    maxPathDist   = 0.4,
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
# Lane Localizer — odometry corrected by the lane the camera sees
#   in : ${t(odomInTopic)} (Odometry, dead reckoning) · ${t(obsTopic)} (BEV Lane JSON)
#        ${t(pathTopic)} (Path: the route = lane centre line) · /initialpose (reset)
#   out: ${t(odomOutTopic)} (Odometry, map frame) · ${t(statusTopic)} (JSON)
#        ${t(lostTopic)} (Bool: True = camera and odometry disagree — stop the car)
# pose = T ∘ odometry; each lane observation nudges T sideways (gain_lateral) and
# in heading (gain_heading). Distance along the lane is not observable: pure odometry.
# =============================================================================

import json
import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
${LIVE_PARAMS_IMPORT_PY}
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, String

SEARCH = 60    # route points searched around the last match (avoids jumping to a crossing lane)


${LIVE_PARAMS_HELPER_PY}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(T, P):
    """T ∘ P for 2-D poses (x, y, yaw)."""
    c, s = math.cos(T[2]), math.sin(T[2])
    return (T[0] + c * P[0] - s * P[1], T[1] + s * P[0] + c * P[1], wrap(T[2] + P[2]))


def solve(F, P):
    """The T with T ∘ P = F."""
    yaw = wrap(F[2] - P[2])
    c, s = math.cos(yaw), math.sin(yaw)
    return (F[0] - (c * P[0] - s * P[1]), F[1] - (s * P[0] + c * P[1]), yaw)


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('odom_in_topic',    '${t(odomInTopic)}')
        self.declare_parameter('odom_out_topic',   '${t(odomOutTopic)}')
        self.declare_parameter('obs_topic',        '${t(obsTopic)}')
        self.declare_parameter('path_topic',       '${t(pathTopic)}')
        self.declare_parameter('status_topic',     '${t(statusTopic)}')
        self.declare_parameter('lost_topic',       '${t(lostTopic)}')
        self.declare_parameter('lost_after',       ${parseInt(lostAfter, 10) >= 0 ? parseInt(lostAfter, 10) : 10})      # rejected observations in a row -> lost (0 = never)
        self.declare_parameter('enabled',          ${bool(enabled, true) ? "True" : "False"})     # live: off = pure odometry
        self.declare_parameter('gain_lateral',     ${pyFloat(gainLateral, 0.3)})      # share of the sideways error fixed per observation
        self.declare_parameter('gain_heading',     ${pyFloat(gainHeading, 0.2)})      # share of the heading error fixed per observation
        self.declare_parameter('gate_lateral',     ${pyFloat(gateLateral, 0.1)})      # m: bigger disagreement = wrong lane / bad frame
        self.declare_parameter('gate_heading_deg', ${pyFloat(gateHeadingDeg, 20)})
        self.declare_parameter('min_quality',      ${pyFloat(minQuality, 0.4)})
        self.declare_parameter('max_path_dist',    ${pyFloat(maxPathDist, 0.4)})      # m: further from the route = not on it
        self.declare_parameter('max_obs_age',      0.3)      # s

        gp = lambda n: self.get_parameter(n).value
        self.enabled = bool(gp('enabled'))
        self.k_lat, self.k_head = float(gp('gain_lateral')), float(gp('gain_heading'))
        self.gate_lat, self.gate_head = float(gp('gate_lateral')), math.radians(float(gp('gate_heading_deg')))
        self.min_q, self.max_path_dist = float(gp('min_quality')), float(gp('max_path_dist'))
        self.max_age = float(gp('max_obs_age'))
        self.lost_after = int(gp('lost_after'))
        self._reject_streak = 0
        self._lost = False

        self._T = (0.0, 0.0, 0.0)
        self._raw = None              # last odometry pose (x, y, yaw)
        self._last_odom = None        # last Odometry message (twist, covariance)
        self._path = None             # (xs, ys) of the route
        self._idx = None              # last matched route segment
        self._stats = {'applied': 0, 'rejected': 0, 'skipped': 0, 'last': None, 'why': 'waiting for a lane'}

        self.create_subscription(Odometry, gp('odom_in_topic'), self._on_odom, 20)
        self.create_subscription(String, gp('obs_topic'), self._on_obs, 10)
        # Latched like the Route Tracker's: the map server publishes the route once.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Path, gp('path_topic'), self._on_path, latched)
        self.create_subscription(PoseWithCovarianceStamped, '${t("/initialpose")}', self._on_initialpose, 1)
        self._pub = self.create_publisher(Odometry, gp('odom_out_topic'), 20)
        self._status_pub = self.create_publisher(String, gp('status_topic'), 10)
        self._lost_pub = self.create_publisher(Bool, gp('lost_topic'), 10)
        self.create_timer(0.5, self._publish_status)

${liveParamsInitPy({
    enabled:          ["'enabled'", "lambda v: str(v).lower() in ('true', '1', 'yes')"],
    gain_lateral:     ["'k_lat'", "lambda v: min(1.0, max(0.0, float(v)))"],
    gain_heading:     ["'k_head'", "lambda v: min(1.0, max(0.0, float(v)))"],
    gate_lateral:     ["'gate_lat'", "float"],
    gate_heading_deg: ["'gate_head'", "lambda v: math.radians(float(v))"],
    min_quality:      ["'min_q'", "float"],
    max_path_dist:    ["'max_path_dist'", "float"],
    max_obs_age:      ["'max_age'", "float"],
    lost_after:       ["'lost_after'", "lambda v: max(0, int(v))"],
  })}
        self.get_logger().info(
            f'Lane Localizer: {gp("odom_in_topic")} + {gp("obs_topic")} + {gp("path_topic")} -> {gp("odom_out_topic")}')

    # ── inputs ───────────────────────────────────────────────────────────────
    def _on_path(self, msg):
        if not msg.poses:
            self._path = None
            return
        self._path = (np.array([p.pose.position.x for p in msg.poses]),
                      np.array([p.pose.position.y for p in msg.poses]))
        self._idx = None

    def _on_initialpose(self, _msg):
        self._T = (0.0, 0.0, 0.0)        # QCar Odometry restarts from the same pose
        self._idx = None
        self._set_lost(False, 'start pose set')
        self.get_logger().info('initial pose: correction reset')

    def _on_odom(self, msg):
        p = msg.pose.pose
        self._raw = (p.position.x, p.position.y, yaw_of(p.orientation))
        self._last_odom = msg
        x, y, yaw = compose(self._T, self._raw)
        out = Odometry()
        out.header = msg.header
        out.child_frame_id = msg.child_frame_id
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.position.z = p.position.z
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        out.pose.covariance = msg.pose.covariance
        out.twist = msg.twist                  # body-frame velocities: unchanged by T
        self._pub.publish(out)

    # ── correction ───────────────────────────────────────────────────────────
    def nearest(self, x, y):
        """(foot x, foot y, route yaw, sideways offset + left, distance) at the route segment nearest (x, y)."""
        xs, ys = self._path
        n = len(xs)
        if n < 2:
            return None
        lo, hi = (0, n - 1) if self._idx is None else (max(0, self._idx - SEARCH), min(n - 1, self._idx + SEARCH))
        ax, ay, bx, by = xs[lo:hi], ys[lo:hi], xs[lo + 1:hi + 1], ys[lo + 1:hi + 1]
        dx, dy = bx - ax, by - ay
        L2 = np.maximum(dx * dx + dy * dy, 1e-12)
        u = np.clip(((x - ax) * dx + (y - ay) * dy) / L2, 0.0, 1.0)
        fx, fy = ax + u * dx, ay + u * dy
        dist = np.hypot(x - fx, y - fy)
        i = int(np.argmin(dist))
        self._idx = lo + i
        th = math.atan2(dy[i], dx[i])
        side = -math.sin(th) * (x - fx[i]) + math.cos(th) * (y - fy[i])
        return fx[i], fy[i], th, side, float(dist[i])

    def _on_obs(self, msg):
        st = self._stats
        try:
            obs = json.loads(msg.data)
        except ValueError:
            return
        why = None
        if not self.enabled:
            why = 'disabled'
        elif self._raw is None:
            why = 'no odometry yet'
        elif self._path is None:
            why = 'no route (set a goal)'
        elif not obs.get('valid') or (obs.get('quality') or 0.0) < self.min_q:
            why = 'lane not seen well enough'
        elif time.time() - float(obs.get('stamp', 0.0)) > self.max_age:
            why = 'lane observation too old'
        if why:
            st['skipped'] += 1
            st['why'] = why
            return
        x, y, yaw = compose(self._T, self._raw)
        near = self.nearest(x, y)
        if near is None or near[4] > self.max_path_dist:
            st['skipped'] += 1
            st['why'] = 'car is not on the route'
            return
        _, _, th, e_pred, _ = near
        d_e = float(obs['offset']) - e_pred
        d_h = wrap(float(obs['heading']) - wrap(yaw - th))
        st['last'] = {'d_lateral': round(d_e, 4), 'd_heading_deg': round(math.degrees(d_h), 2)}
        if abs(d_e) > self.gate_lat or abs(d_h) > self.gate_head:
            st['rejected'] += 1
            st['why'] = 'rejected: camera and odometry disagree too much (gates)'
            self._reject_streak += 1
            if self.lost_after and self._reject_streak >= self.lost_after:
                self._set_lost(True, f'{self._reject_streak} lane observations in a row disagree with the odometry '
                                     f'(last: {d_e * 100:+.0f} cm, {math.degrees(d_h):+.0f} deg)')
            return
        self._reject_streak = 0
        self._set_lost(False, 'camera and odometry agree again')
        nx, ny = -math.sin(th), math.cos(th)          # route's left normal
        F = (x + self.k_lat * d_e * nx, y + self.k_lat * d_e * ny, wrap(yaw + self.k_head * d_h))
        self._T = solve(F, self._raw)
        st['applied'] += 1
        st['why'] = 'correcting'

    def _set_lost(self, lost, why):
        if lost != self._lost:
            self._lost = lost
            if lost:
                self.get_logger().error(f'LOST: {why} - stopping (set the start pose again to continue)')
            else:
                self.get_logger().info(f'localized again: {why}')
            self._lost_pub.publish(Bool(data=lost))

    def _publish_status(self):
        self._lost_pub.publish(Bool(data=self._lost))     # also periodically, for late subscribers
        st = dict(self._stats)
        st.update(enabled=self.enabled, route=self._path is not None, lost=self._lost,
                  reject_streak=self._reject_streak,
                  correction={'x': round(self._T[0], 4), 'y': round(self._T[1], 4),
                              'yaw_deg': round(math.degrees(self._T[2]), 2)})
        self._status_pub.publish(String(data=json.dumps(st)))


def main(args=None):
    rclpy.init(args=args)
    node = ${className}()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
