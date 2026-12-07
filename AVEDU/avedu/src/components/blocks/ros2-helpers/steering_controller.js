// =============================================================================
// steering_controller.js
// Generator for the `steeringController` RosFlow node ("Steering Controller").
//
// /tracking (Route Tracker JSON) ─▶ steering law ─▶ /steer_cmd (Float32, rad, + = left)
//
// The law is the live parameter `algorithm` — switch it from the Params widget
// while the car drives to compare controllers on the same route:
//   pure_pursuit  δ = atan(2 L sin α / ld)            α = angle to the lookahead point
//   stanley       δ = ψe − atan(k · e_front / (ks + v))
//   pid_cte       δ = ff·atan(L κ) + kh·ψe − (Kp e + Ki ∫e + Kd ė)
// (e = cte, + = car left of the path; ψe = heading error; κ = path curvature)
// Every law's gains are live parameters too.
// Reverse (/tracking direction = −1): the tracker gives errors in the TRAVEL
// frame; backing up, a steering angle turns the travel path the other way
// (ω = v·tanδ/L with v < 0), so the law's δ is mirrored.
// =============================================================================

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

export const STEERING_ALGORITHMS = ["pure_pursuit", "stanley", "pid_cte"];

export function generateSteeringControllerCode(d) {
  if (!d) return "";
  const {
    nodeName      = "steering_controller",
    algorithm     = "pure_pursuit",
    trackingTopic = "/tracking",
    steerTopic    = "/steer_cmd",
    wheelbase     = 0.26,
    maxSteer      = 0.5,
    stanleyK      = 1.5,
    stanleySoft   = 0.3,
    pidKp         = 2.0,
    pidKi         = 0.0,
    pidKd         = 0.3,
    headingGain   = 1.0,
    feedforward   = true,
    canvasId,
  } = d;
  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const t = (x) => enforceWorkspace(x, ctx);
  const algo = STEERING_ALGORITHMS.includes(algorithm) ? algorithm : "pure_pursuit";
  const className = pascalCase(nodeName);
  const ff = feedforward === true || feedforward === "true";

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Steering Controller — ${trackingTopic} → ${steerTopic} (steering angle, rad)
# algorithm (live): ${algo}   ·   options: ${STEERING_ALGORITHMS.join(" | ")}
# =============================================================================

import json
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
${LIVE_PARAMS_IMPORT_PY}
from std_msgs.msg import Float32, String


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('algorithm',      '${algo}')
        self.declare_parameter('tracking_topic', '${t(trackingTopic)}')
        self.declare_parameter('steer_topic',    '${t(steerTopic)}')
        self.declare_parameter('wheelbase',      ${pyFloat(wheelbase, 0.26)})    # m
        self.declare_parameter('max_steer',      ${pyFloat(maxSteer, 0.5)})      # rad
        # stanley
        self.declare_parameter('stanley_k',      ${pyFloat(stanleyK, 1.5)})
        self.declare_parameter('stanley_soft',   ${pyFloat(stanleySoft, 0.3)})   # m/s, avoids ÷0 at low speed
        # pid_cte
        self.declare_parameter('kp',             ${pyFloat(pidKp, 2.0)})
        self.declare_parameter('ki',             ${pyFloat(pidKi, 0.0)})
        self.declare_parameter('kd',             ${pyFloat(pidKd, 0.3)})
        self.declare_parameter('heading_gain',   ${pyFloat(headingGain, 1.0)})
        self.declare_parameter('feedforward',    ${ff ? "True" : "False"})       # add atan(L·κ)

        gp = lambda n: self.get_parameter(n).value
        self._algo = str(gp('algorithm'))
        self._L, self._max = float(gp('wheelbase')), abs(float(gp('max_steer')))
        self._k, self._soft = float(gp('stanley_k')), float(gp('stanley_soft'))
        self._kp, self._ki, self._kd = float(gp('kp')), float(gp('ki')), float(gp('kd'))
        self._kh, self._ff = float(gp('heading_gain')), bool(gp('feedforward'))

        self._pub = self.create_publisher(Float32, gp('steer_topic'), 10)
        self.create_subscription(String, gp('tracking_topic'), self._tracking_cb, 10)
        self._ei, self._e_prev, self._t_prev = 0.0, None, None

${liveParamsInitPy({
    algorithm:    ["lambda v: self._switch(v)", `live_choice(${STEERING_ALGORITHMS.map((a) => `'${a}'`).join(", ")})`],
    wheelbase:    ["'_L'",    "float"],
    max_steer:    ["'_max'",  "lambda v: abs(float(v))"],
    stanley_k:    ["'_k'",    "float"],
    stanley_soft: ["'_soft'", "float"],
    kp:           ["'_kp'",   "float"],
    ki:           ["'_ki'",   "float"],
    kd:           ["'_kd'",   "float"],
    heading_gain: ["'_kh'",   "float"],
    feedforward:  ["'_ff'",   "bool"],
  })}
        self.get_logger().info(f'Steering: {self._algo}')

    def _switch(self, algo):
        self._algo = algo
        self._ei, self._e_prev = 0.0, None     # fresh integrator for the new law
        self.get_logger().info(f'Steering algorithm → {algo}')

    # ── steering laws ─────────────────────────────────────────────────────────
    def pure_pursuit(self, tr):
        la = tr['lookahead']
        alpha = math.atan2(la['y_car'], la['x_car'])
        return math.atan2(2.0 * self._L * math.sin(alpha), max(la['distance'], 1e-3))

    def stanley(self, tr):
        return tr['heading_error'] - math.atan2(self._k * tr['cte_front'], self._soft + abs(tr['v']))

    def pid_cte(self, tr):
        now = time.monotonic()
        e = tr['cte']
        dt = 0.05 if self._t_prev is None else max(1e-3, now - self._t_prev)
        self._ei = max(-1.0, min(1.0, self._ei + e * dt))
        de = 0.0 if self._e_prev is None else (e - self._e_prev) / dt
        self._e_prev, self._t_prev = e, now
        ff = math.atan(self._L * tr['curvature']) if self._ff else 0.0
        return ff + self._kh * tr['heading_error'] - (self._kp * e + self._ki * self._ei + self._kd * de)

    def _tracking_cb(self, msg):
        try:
            tr = json.loads(msg.data)
        except ValueError:
            return
        delta = 0.0 if tr.get('goal_reached') else getattr(self, self._algo)(tr)
        if tr.get('direction', 1) < 0:
            delta = -delta
        delta = max(-self._max, min(self._max, delta))
        self._pub.publish(Float32(data=float(delta)))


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
