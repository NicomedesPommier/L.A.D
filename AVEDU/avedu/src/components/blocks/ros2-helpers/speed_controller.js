// =============================================================================
// speed_controller.js
// Generator for the `speedController` RosFlow node ("Speed Controller").
//
// /speed_ref (Float32, m/s) + measured speed (from /odom poses) ─▶ /speed_cmd
//
// algorithm (live):
//   open_loop  cmd = ref                                (perfect actuator assumption)
//   pid        cmd = ref + Kp e + Ki ∫e + Kd ė,  e = ref − v   (feed-forward + PID)
//              anti-windup: ∫e only grows while the output isn't slew/limit-clipped
// Both respect max_accel / max_decel (slew limit) and [v_min, v_max].
// Reverse: a negative reference backs the car up (allow_reverse); the range is
// then [−v_max, v_max] and the governor caps the MAGNITUDE.
// cap_at_ref (governor, default on): never command more than the reference —
// turn it off to watch a PID overshoot a speed limit.
// =============================================================================

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

export const SPEED_ALGORITHMS = ["open_loop", "pid"];

export function generateSpeedControllerCode(d) {
  if (!d) return "";
  const {
    nodeName   = "speed_controller",
    algorithm  = "pid",
    refTopic   = "/speed_ref",
    odomTopic  = "/odom",
    cmdTopic   = "/speed_cmd",
    kp         = 0.4,
    ki         = 0.3,
    kd         = 0.0,
    vMin       = 0.0,
    vMax       = 1.0,
    maxAccel   = 0.8,
    maxDecel   = 1.5,
    rateHz     = 20,
    capAtRef   = true,
    canvasId,
  } = d;
  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const t = (x) => enforceWorkspace(x, ctx);
  const algo = SPEED_ALGORITHMS.includes(algorithm) ? algorithm : "pid";
  const className = pascalCase(nodeName);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Speed Controller — ${refTopic} + ${odomTopic} → ${cmdTopic} (m/s)
# algorithm (live): ${algo}   ·   options: ${SPEED_ALGORITHMS.join(" | ")}
# =============================================================================

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
${LIVE_PARAMS_IMPORT_PY}
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('algorithm',  '${algo}')
        self.declare_parameter('ref_topic',  '${t(refTopic)}')
        self.declare_parameter('odom_topic', '${t(odomTopic)}')
        self.declare_parameter('cmd_topic',  '${t(cmdTopic)}')
        self.declare_parameter('kp',         ${pyFloat(kp, 0.4)})
        self.declare_parameter('ki',         ${pyFloat(ki, 0.3)})
        self.declare_parameter('kd',         ${pyFloat(kd, 0.0)})
        self.declare_parameter('v_min',      ${pyFloat(vMin, 0.0)})       # m/s
        self.declare_parameter('v_max',      ${pyFloat(vMax, 1.0)})       # m/s
        self.declare_parameter('max_accel',  ${pyFloat(maxAccel, 0.8)})   # m/s² (0 = no limit)
        self.declare_parameter('max_decel',  ${pyFloat(maxDecel, 1.5)})   # m/s² (0 = no limit)
        self.declare_parameter('rate_hz',    ${pyFloat(rateHz, 20)})
        self.declare_parameter('cap_at_ref', ${capAtRef === false || capAtRef === "false" ? "False" : "True"})   # governor
        self.declare_parameter('allow_reverse', True)

        gp = lambda n: self.get_parameter(n).value
        self._algo = str(gp('algorithm'))
        self._kp, self._ki, self._kd = float(gp('kp')), float(gp('ki')), float(gp('kd'))
        self._v_min, self._v_max = float(gp('v_min')), float(gp('v_max'))
        self._acc, self._dec = float(gp('max_accel')), float(gp('max_decel'))
        self._cap = bool(gp('cap_at_ref'))
        self._reverse = bool(gp('allow_reverse'))

        self._ref, self._v = 0.0, 0.0
        self._last_pose = None
        self._ei, self._e_prev, self._cmd = 0.0, None, 0.0
        self._clipped = False            # last output was slew/limit-clipped → freeze ∫e
        self._last_ref = None
        self._t_prev = time.monotonic()
        self.create_subscription(Float32, gp('ref_topic'), lambda m: setattr(self, '_ref', float(m.data)), 10)
        self.create_subscription(Odometry, gp('odom_topic'), self._odom_cb, 10)
        self._pub = self.create_publisher(Float32, gp('cmd_topic'), 10)
        self.create_timer(1.0 / max(1.0, float(gp('rate_hz'))), self._tick)

${liveParamsInitPy({
    algorithm: ["lambda v: self._switch(v)", `live_choice(${SPEED_ALGORITHMS.map((a) => `'${a}'`).join(", ")})`],
    kp:        ["'_kp'",    "float"],
    ki:        ["'_ki'",    "float"],
    kd:        ["'_kd'",    "float"],
    v_min:     ["'_v_min'", "float"],
    v_max:     ["'_v_max'", "float"],
    max_accel: ["'_acc'",   "float"],
    max_decel: ["'_dec'",   "float"],
    cap_at_ref: ["'_cap'",  "bool"],
    allow_reverse: ["'_reverse'", "bool"],
  })}
        self.get_logger().info(f'Speed control: {self._algo}')

    def _switch(self, algo):
        self._algo = algo
        self._ei, self._e_prev = 0.0, None
        self.get_logger().info(f'Speed algorithm → {algo}')

    def _odom_cb(self, msg):
        # The browser sim publishes /odom with zero twist → speed from pose differences.
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        now = time.monotonic()
        if self._last_pose is not None:
            x0, y0, t0 = self._last_pose
            dt = now - t0
            if dt > 1e-3:
                v = ((p.x - x0) * math.cos(yaw) + (p.y - y0) * math.sin(yaw)) / dt
                self._v = 0.7 * self._v + 0.3 * v
        self._last_pose = (p.x, p.y, now)

    def open_loop(self, ref, dt):
        return ref

    def pid(self, ref, dt):
        if self._last_ref is not None and ref * self._last_ref < 0:
            self._ei, self._e_prev = 0.0, None        # direction flipped: start fresh
        self._last_ref = ref
        e = ref - self._v
        if abs(ref) <= 1e-3 and abs(self._v) < 0.02:
            self._ei = 0.0                       # parked: don't wind up
        if not self._clipped:
            self._ei = max(-1.0, min(1.0, self._ei + e * dt))
        de = 0.0 if self._e_prev is None else (e - self._e_prev) / dt
        self._e_prev = e
        return ref + self._kp * e + self._ki * self._ei + self._kd * de

    def _tick(self):
        now = time.monotonic()
        dt = max(1e-3, now - self._t_prev)
        self._t_prev = now
        raw = getattr(self, self._algo)(self._ref, dt)
        lo = -self._v_max if self._reverse else self._v_min
        target = max(lo, min(self._v_max, raw))
        # The command never points the OTHER way from the reference (a PID
        # braking from forward motion must not command reverse), and a zero
        # reference means stop. Governor: never beyond the reference either.
        if self._ref > 0:
            target = max(0.0, target)
            if self._cap:
                target = min(target, self._ref)
        elif self._ref < 0:
            target = min(0.0, target)
            if self._cap:
                target = max(target, self._ref)
        else:
            target = 0.0
        # Slew limit — what a real drivetrain can do.
        if self._acc > 0 and target > self._cmd:
            target = min(target, self._cmd + self._acc * dt)
        if self._dec > 0 and target < self._cmd:
            target = max(target, self._cmd - self._dec * dt)
        self._clipped = abs(target - raw) > 1e-6
        self._cmd = target
        self._pub.publish(Float32(data=float(target)))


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
