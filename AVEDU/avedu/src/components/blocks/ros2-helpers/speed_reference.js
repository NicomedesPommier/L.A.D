// =============================================================================
// speed_reference.js
// Generator for the `speedReference` RosFlow node ("Speed Reference").
//
// Decides HOW FAST the car should go (the controller decides how to get there):
//
//   source (live):  fixed  → v_ref parameter
//                   topic  → any std_msgs/Float32 publisher (Constant Float, a
//                            student's own planner, …) on ref_topic
//                   map    → the route's speed limit (Lanelet2 speed_limit tag),
//                            v_ref where the map has none
//   then limits:    map speed limits (obey_speed_limits), braking ahead of a
//                   lower one: v ≤ √(v_zone² + 2·a_brake·d)
//                   curves: v ≤ √(a_lat / |κ|)                (curve_lat_accel)
//                   stop lines: v ≤ √(2·a_brake·(d − margin)) for red/yellow
//                   lights and stop signs (full stop, wait, go)
//                   goal: same braking profile down to 0
//   light state:    light_source = ground_truth (sim /traffic_lights)
//                                | detector (Traffic Light Detector block)
//                                | off
//
// Reverse: on stretches the tracker marks direction = −1 the reference is
// NEGATIVE and capped at reverse_speed; the car comes to a stop at every cusp
// (change of direction) and at the goal, creeping the last centimetres so
// parking ends where it should.
// Out: /speed_ref (Float32 m/s) + /speed_ref/reason (String: why that speed).
// =============================================================================

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

export const SPEED_SOURCES = ["fixed", "topic", "map"];
export const LIGHT_SOURCES = ["ground_truth", "detector", "off"];

const bool = (v, def) => (v === undefined ? def : v === true || v === "true");

export function generateSpeedReferenceCode(d) {
  if (!d) return "";
  const {
    nodeName        = "speed_reference",
    source          = "fixed",
    vRef            = 0.4,
    refTopic        = "/v_ref",
    trackingTopic   = "/tracking",
    outTopic        = "/speed_ref",
    curveLatAccel   = 0.6,
    brakeDecel      = 0.5,
    stopMargin      = 0.05,
    lightSource     = "ground_truth",
    lightsTopic     = "/traffic_lights",
    detectorTopic   = "/traffic_light/state",
    detectorRange   = 1.5,
    stopSignWait    = 1.0,
    reverseSpeed    = 0.15,
    canvasId,
  } = d;
  const obeyLimits = bool(d.obeySpeedLimits, true);
  const stopAtGoal = bool(d.stopAtGoal, true);
  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const t = (x) => enforceWorkspace(x, ctx);
  const src = SPEED_SOURCES.includes(source) ? source : "fixed";
  const lsrc = LIGHT_SOURCES.includes(lightSource) ? lightSource : "ground_truth";
  const className = pascalCase(nodeName);
  const choice = (opts) => `live_choice(${opts.map((o) => `'${o}'`).join(", ")})`;

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Speed Reference — how fast the car should go
# source (live): ${src}  (${SPEED_SOURCES.join(" | ")})   v_ref ${vRef} m/s
# lights: ${lsrc}  (${LIGHT_SOURCES.join(" | ")})
# In : ${trackingTopic} (Route Tracker) · ${refTopic} (Float32, source=topic)
#      ${lightsTopic} (sim ground truth) · ${detectorTopic} (detector)
# Out: ${outTopic} (Float32 m/s) · ${outTopic}/reason (String)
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

        self.declare_parameter('source',            '${src}')
        self.declare_parameter('v_ref',             ${pyFloat(vRef, 0.4)})            # m/s
        self.declare_parameter('ref_topic',         '${t(refTopic)}')
        self.declare_parameter('tracking_topic',    '${t(trackingTopic)}')
        self.declare_parameter('out_topic',         '${t(outTopic)}')
        self.declare_parameter('obey_speed_limits', ${obeyLimits ? "True" : "False"})
        self.declare_parameter('curve_lat_accel',   ${pyFloat(curveLatAccel, 0.6)})   # m/s², 0 = off
        self.declare_parameter('brake_decel',       ${pyFloat(brakeDecel, 0.5)})      # m/s²
        self.declare_parameter('stop_margin',       ${pyFloat(stopMargin, 0.05)})     # m before the line
        self.declare_parameter('stop_at_goal',      ${stopAtGoal ? "True" : "False"})
        self.declare_parameter('light_source',      '${lsrc}')
        self.declare_parameter('lights_topic',      '${t(lightsTopic)}')
        self.declare_parameter('detector_topic',    '${t(detectorTopic)}')
        self.declare_parameter('detector_range',    ${pyFloat(detectorRange, 1.5)})   # m — trust the detector this close
        self.declare_parameter('stop_sign_wait',    ${pyFloat(stopSignWait, 1.0)})    # s
        self.declare_parameter('reverse_speed',     ${pyFloat(reverseSpeed, 0.15)})   # m/s cap when backing up
        self.declare_parameter('creep_speed',       0.04)                             # m/s for the last cm

        gp = lambda n: self.get_parameter(n).value
        self._source, self._v_ref = str(gp('source')), float(gp('v_ref'))
        self._obey, self._a_lat = bool(gp('obey_speed_limits')), float(gp('curve_lat_accel'))
        self._a_brake, self._margin = max(0.05, float(gp('brake_decel'))), float(gp('stop_margin'))
        self._stop_goal, self._light_src = bool(gp('stop_at_goal')), str(gp('light_source'))
        self._det_range, self._sign_wait = float(gp('detector_range')), float(gp('stop_sign_wait'))
        self._rev_speed, self._creep = abs(float(gp('reverse_speed'))), abs(float(gp('creep_speed')))

        self._topic_ref = None           # latest Float32 on ref_topic
        self._gt = {}                    # lanelet id → light state (ground truth)
        self._det_state = 'none'         # latest detector state
        self._served = set()             # stop-sign lanelets already stopped at
        self._wait_since = None

        self.create_subscription(String, gp('tracking_topic'), self._tracking_cb, 10)
        self.create_subscription(Float32, gp('ref_topic'), lambda m: setattr(self, '_topic_ref', float(m.data)), 10)
        self.create_subscription(String, gp('lights_topic'), self._lights_cb, 10)
        self.create_subscription(String, gp('detector_topic'), lambda m: setattr(self, '_det_state', m.data.strip().lower()), 10)
        self._pub = self.create_publisher(Float32, gp('out_topic'), 10)
        self._pub_reason = self.create_publisher(String, gp('out_topic') + '/reason', 10)
        self._last_reason = None

${liveParamsInitPy({
    source:            ["'_source'",    choice(SPEED_SOURCES)],
    v_ref:             ["'_v_ref'",     "float"],
    obey_speed_limits: ["'_obey'",      "bool"],
    curve_lat_accel:   ["'_a_lat'",     "float"],
    brake_decel:       ["'_a_brake'",   "lambda v: max(0.05, float(v))"],
    stop_margin:       ["'_margin'",    "float"],
    stop_at_goal:      ["'_stop_goal'", "bool"],
    light_source:      ["'_light_src'", choice(LIGHT_SOURCES)],
    detector_range:    ["'_det_range'", "float"],
    stop_sign_wait:    ["'_sign_wait'", "float"],
    reverse_speed:     ["'_rev_speed'", "lambda v: abs(float(v))"],
    creep_speed:       ["'_creep'",     "lambda v: abs(float(v))"],
  })}

    def _lights_cb(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        self._gt = {lid: l['state'] for l in data.get('lights', []) for lid in l.get('lanelets', [])}

    def _brake_to(self, distance):
        """Fastest speed from which we can still stop within \`distance\`."""
        return math.sqrt(max(0.0, 2.0 * self._a_brake * max(0.0, distance - self._margin)))

    def _light_state(self, stop):
        if self._light_src == 'ground_truth':
            return self._gt.get(stop['lanelet'], 'unknown')
        if self._light_src == 'detector':
            return self._det_state if stop['distance'] <= self._det_range else 'unknown'
        return 'green'

    def _tracking_cb(self, msg):
        try:
            tr = json.loads(msg.data)
        except ValueError:
            return
        # 1. base speed from the chosen source
        if self._source == 'topic':
            v, reason = (self._topic_ref, 'topic') if self._topic_ref is not None else (0.0, 'waiting for ref_topic')
        elif self._source == 'map':
            lim = tr.get('speed_limit')
            v, reason = (lim, 'map speed limit') if lim else (self._v_ref, 'v_ref (no map limit here)')
        else:
            v, reason = self._v_ref, 'v_ref'
        limits = []
        # 2. map speed limit
        if self._obey and tr.get('speed_limit'):
            limits.append((tr['speed_limit'], 'speed limit'))
        if self._obey:
            for z in tr.get('limits_ahead', []):
                limits.append((math.sqrt(z['value'] ** 2 + 2.0 * self._a_brake * max(0.0, z['distance'])),
                               f"speed limit {z['value']:.2f} in {z['distance']:.2f} m"))
        # 3. curves
        k = abs(tr.get('curvature', 0.0))
        if self._a_lat > 0 and k > 1e-3:
            limits.append((math.sqrt(self._a_lat / k), f'curve (r={1 / k:.2f} m)'))
        # 4. stop lines
        stop = tr.get('stop')
        if stop and stop['kind'] == 'traffic_light':
            state = self._light_state(stop)
            can_stop = self._brake_to(stop['distance']) >= abs(tr.get('v', 0.0)) - 0.02
            if state == 'red' or (state == 'yellow' and can_stop):
                limits.append((self._brake_to(stop['distance']), f"{state} light in {stop['distance']:.2f} m"))
        elif stop and stop['kind'] == 'stop_sign' and stop['lanelet'] not in self._served:
            limits.append((self._brake_to(stop['distance']), f"stop sign in {stop['distance']:.2f} m"))
            if stop['distance'] < self._margin + 0.08 and abs(tr.get('v', 0.0)) < 0.03:
                self._wait_since = self._wait_since or time.monotonic()
                if time.monotonic() - self._wait_since >= self._sign_wait:
                    self._served.add(stop['lanelet'])
                    self._wait_since = None
        if stop is None:
            self._served.clear()          # nothing ahead → stop signs count again next lap
        # 5. goal — brake to it, then creep the last centimetres (parking precision)
        if self._stop_goal:
            rem = tr.get('remaining', 1e9)
            if tr.get('goal_reached') and rem < 0.015:
                limits.append((0.0, 'goal reached'))
            else:
                limits.append((max(self._brake_to(rem + self._margin), self._creep), 'approaching goal'))
        # 6. reverse stretches and changes of direction
        direction = tr.get('direction', 1)
        if direction < 0:
            limits.append((self._rev_speed, 'reversing'))
        cusp = tr.get('cusp')
        if cusp is not None:
            d = cusp['distance']
            limits.append((0.0 if d < 0.015 else max(self._brake_to(d + self._margin), self._creep),
                           f"change of direction in {d:.2f} m"))

        for lv, why in limits:
            if lv < v:
                v, reason = lv, why
        v = max(0.0, v) * (1 if direction >= 0 else -1)   # signed: negative = reverse
        self._pub.publish(Float32(data=float(v)))
        if reason != self._last_reason:
            self._last_reason = reason
            self._pub_reason.publish(String(data=f'{v:.2f} m/s — {reason}'))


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
