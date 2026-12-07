// =============================================================================
// park.js
// Generator for the `parkCar` RosFlow node ("Park").
//
// The last metres into a parking stall. Lane routing (Lanelet2 Map + Go To "P3")
// stops the car on the lane beside the stall; this node then asks Nav2's
// "Parking" planner (Smac Hybrid-A*, Reeds-Shepp: forward AND reverse) for a
// manoeuvre into the stall and publishes it on /planned_path — the same Route
// Tracker + controllers drive it, reversing where the path says so.
//
//   param park:=true + spot:=P3 ─ sends the Go To itself ─┐ (Params widget)
//   /goal_node "P3"  ─ remembers the stall ─┐
//   /park "P3"       ─ park right now ──────┤   /parking_spots (map server)
//   /tracking goal_reached ─────────────────┴─▶ ComputePathToPose(planner_id=Parking)
//                                               ─▶ /planned_path  + /parking/status
// Style (live): auto (perpendicular → back in, angled → nose in, parallel →
// along the curb) · nose_in · back_in.
// Needs: ros2 launch qcar_bringup nav2_lanelet.launch.py sim_ns:=/ws_<canvas id with underscores>
// =============================================================================

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

export const PARK_STYLES = ["auto", "nose_in", "back_in"];

export function generateParkCode(d) {
  if (!d) return "";
  const {
    nodeName   = "park",
    style      = "auto",
    plannerId  = "Parking",
    maxPasses  = 3,
    posTol     = 0.05,
    yawTolDeg  = 12,
    pullOut    = 0.3,
    spot       = "",
    park       = false,
    actionName = "/compute_path_to_pose",
    canvasId,
  } = d;
  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const t = (x) => enforceWorkspace(x, ctx);
  const st = PARK_STYLES.includes(style) ? style : "auto";
  const nav2Cmd = ctx.isQCarMode
    ? "ros2 launch qcar_bringup nav2_lanelet.launch.py qcar:=true"
    : `ros2 launch qcar_bringup nav2_lanelet.launch.py sim_ns:=${t("/goal_node").replace(/\/goal_node$/, "")}`;
  const className = pascalCase(nodeName);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Park — drive the last metres INTO a parking stall
# Trigger : params park:=true + spot:=P3 (ROS Params widget / ros2 param set),
#           Go To "P3" (${t("/goal_node")}) then arrival, or ${t("/park")} "P3" (now)
# Planner : Nav2 ${actionName} planner_id=${plannerId} (Reeds-Shepp: can reverse)
# Out     : ${t("/planned_path")} (for the Route Tracker) · ${t("/parking/status")}
# style (live): ${st}  ·  options: ${PARK_STYLES.join(" | ")}
# Correction passes: if the car stops more than pos_tol / yaw_tol off, it plans
# again from where it is (up to max_passes manoeuvres in total). Centred but
# crooked in a perpendicular/angled stall → pull out pull_out m toward the
# entry, then straight back in (a car can't turn on the spot).
# =============================================================================

import json
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
${LIVE_PARAMS_IMPORT_PY}
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from std_msgs.msg import String


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('spot',             '${String(spot).replace(/[^A-Za-z0-9_ -]/g, "").trim()}')   # stall name, e.g. P3
        self.declare_parameter('park',             ${park === true || park === "true" ? "True" : "False"})   # true → go park in 'spot'
        self.declare_parameter('style',            '${st}')
        self.declare_parameter('planner_id',       '${plannerId}')
        self.declare_parameter('max_passes',       ${Math.max(1, parseInt(maxPasses, 10) || 3)})
        self.declare_parameter('pos_tol',          ${pyFloat(posTol, 0.05)})     # m
        self.declare_parameter('yaw_tol_deg',      ${pyFloat(yawTolDeg, 12)})     # °
        self.declare_parameter('pull_out',         ${pyFloat(pullOut, 0.3)})      # m
        self.declare_parameter('action_name',      '${actionName}')
        self.declare_parameter('spots_topic',      '${t("/parking_spots")}')
        self.declare_parameter('goal_node_topic',  '${t("/goal_node")}')
        self.declare_parameter('park_topic',       '${t("/park")}')
        self.declare_parameter('tracking_topic',   '${t("/tracking")}')
        self.declare_parameter('path_topic',       '${t("/planned_path")}')
        self.declare_parameter('annotation_topic', '${t("/route_annotations")}')
        self.declare_parameter('status_topic',     '${t("/parking/status")}')

        gp = lambda n: self.get_parameter(n).value
        self._style, self._planner_id = str(gp('style')), str(gp('planner_id'))
        self._max_passes = int(gp('max_passes'))
        self._pos_tol, self._yaw_tol = float(gp('pos_tol')), float(gp('yaw_tol_deg'))
        self._pull_out = float(gp('pull_out'))
        self._spot, self._park = str(gp('spot')).strip(), bool(gp('park'))
        self._pending = self._park   # park:=true at launch → start once the spots arrive
        self._pass = 0           # manoeuvres planned for the current stall
        self._legs = []          # goal poses still to drive in this manoeuvre
        self._path_len = None    # length of the path we published (to ignore stale /tracking)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self._path_pub = self.create_publisher(Path, gp('path_topic'), latched)
        self._ann_pub = self.create_publisher(String, gp('annotation_topic'), latched)
        self._status_pub = self.create_publisher(String, gp('status_topic'), 10)
        self._goal_pub = self.create_publisher(String, gp('goal_node_topic'), 10)
        self._client = ActionClient(self, ComputePathToPose, gp('action_name'))

        self._spots = {}
        self._target = None      # stall name we are heading for
        self._state = 'idle'     # idle → driving (lane route) → planning → parking → idle
        self._pose = None
        self.create_subscription(String, gp('spots_topic'), self._spots_cb, latched)
        self.create_subscription(String, gp('goal_node_topic'), self._goal_node_cb, 10)
        self.create_subscription(String, gp('park_topic'), self._park_now_cb, 10)
        self.create_subscription(String, gp('tracking_topic'), self._tracking_cb, 10)

${liveParamsInitPy({
    park:        ["self._set_park", "bool"],
    spot:        ["self._set_spot", "str"],
    style:       ["'_style'",      `live_choice(${PARK_STYLES.map((s) => `'${s}'`).join(", ")})`],
    planner_id:  ["'_planner_id'", "str"],
    max_passes:  ["'_max_passes'", "int"],
    pos_tol:     ["'_pos_tol'",    "float"],
    yaw_tol_deg: ["'_yaw_tol'",    "float"],
    pull_out:    ["'_pull_out'",   "float"],
  })}
        self.get_logger().info('Park ready — Go To a stall (e.g. "P3") and I take over at the stall')

    # ── inputs ────────────────────────────────────────────────────────────────
    def _spots_cb(self, msg):
        try:
            self._spots = {s['name']: s for s in json.loads(msg.data).get('spots', [])}
        except ValueError:
            return
        self.get_logger().info(f"Parking spots: {', '.join(self._spots) or 'none on this map'}")
        if self._pending and self._spots:
            self._pending = False
            self._start_from_params()

    # ── park / spot parameters ────────────────────────────────────────────────
    def _set_park(self, on):
        self._park = on
        if on:
            self._start_from_params()
        elif self._state != 'idle':
            self._state, self._legs = 'idle', []
            self._status('parking cancelled (park = false) — the car stops at the end of its current path')

    def _set_spot(self, name):
        self._spot = name.strip()
        if self._park:
            self._start_from_params()       # already parking → go to the new stall

    def _start_from_params(self):
        if not self._spot:
            return self._status('set the spot parameter (e.g. P3) to park', warn=True)
        if not self._spots:
            self._pending = True            # map not loaded yet — start when the spots arrive
            return self._status("waiting for the map's parking spots …")
        name = next((n for n in self._spots if n.lower() == self._spot.lower()), None)
        if name is None:
            return self._status(f"unknown parking spot {self._spot!r} — this map has: {', '.join(self._spots)}", warn=True)
        # Same as a Go To: the map server routes the lanes there, _goal_node_cb
        # remembers the stall, and arrival starts the manoeuvre.
        self._goal_pub.publish(String(data=name))

    def _goal_node_cb(self, msg):
        name = msg.data.strip()
        if name in self._spots:
            self._target, self._state, self._pass = name, 'driving', 0
            self._status(f'driving to {name}')
        else:
            self._target, self._state = None, 'idle'   # an ordinary Go To

    def _park_now_cb(self, msg):
        name = msg.data.strip()
        if name not in self._spots:
            return self._status(f'unknown parking spot {name!r}', warn=True)
        self._target, self._state, self._pass = name, 'planning', 0
        self._plan()

    def _tracking_cb(self, msg):
        try:
            tr = json.loads(msg.data)
        except ValueError:
            return
        self._pose = (tr['x'], tr['y'], tr['yaw'])
        stopped = tr.get('goal_reached') and abs(tr.get('v', 0.0)) < 0.03
        if self._state == 'driving' and stopped:
            self._state = 'planning'
            self._plan()
        elif self._state == 'parking' and stopped and abs(tr.get('length', 0.0) - self._path_len) < 0.02:
            if self._legs:                      # pulled out → now straight in
                self._state = 'planning'
                return self._send_leg()
            spot = self._spots[self._target]
            gx, gy, gyaw = self._goal_pose(spot)
            err = math.hypot(tr['x'] - gx, tr['y'] - gy)
            yerr = abs(math.degrees(math.atan2(math.sin(tr['yaw'] - gyaw), math.cos(tr['yaw'] - gyaw))))
            if (err > self._pos_tol or yerr > self._yaw_tol) and self._pass < self._max_passes:
                # Not straight / centred enough: another manoeuvre from here.
                pull_out = err <= self._pos_tol and spot.get('kind') != 'parallel'
                self._status(f'{err * 100:.1f} cm / {yerr:.0f}° off — '
                             + ('pulling out to straighten' if pull_out else 'correcting')
                             + f' (pass {self._pass + 1})')
                self._state = 'planning'
                return self._plan(pull_out)
            self._state = 'idle'
            self._status(f'parked in {self._target}: {err * 100:.1f} cm from the centre, {yerr:.0f}° off'
                         + (f' ({self._pass} manoeuvres)' if self._pass > 1 else ''))

    # ── planning ──────────────────────────────────────────────────────────────
    def _goal_pose(self, spot):
        """Stall centre + the heading the car should end with."""
        x, y = spot['center']
        yaw = spot['yaw'] if spot.get('yaw') is not None else 0.0
        style = self._style
        if style == 'auto':
            style = {'perpendicular': 'back_in', 'angled': 'nose_in'}.get(spot.get('kind'), 'nose_in')
        if style == 'back_in':
            yaw += math.pi
        return x, y, math.atan2(math.sin(yaw), math.cos(yaw))

    def _plan(self, pull_out=False):
        spot = self._spots.get(self._target)
        if spot is None or not spot.get('center'):
            self._state = 'idle'
            return self._status(f'no geometry for {self._target}', warn=True)
        if not self._client.wait_for_server(timeout_sec=2.0):
            self._state = 'idle'
            return self._status('Nav2 is not running — start it: ${nav2Cmd}', warn=True)
        x, y, yaw = self._goal_pose(spot)
        self._legs = [(x, y, yaw)]
        if pull_out and spot.get('entry'):
            # First a point pull_out m from the centre toward the entry, same heading.
            ex, ey = spot['entry']
            d = math.hypot(ex - x, ey - y)
            if d > 1e-3:
                k = self._pull_out / d
                self._legs.insert(0, (x + (ex - x) * k, y + (ey - y) * k, yaw))
        self._pass += 1
        self._status(f'planning the manoeuvre into {self._target} …')
        self._send_leg()

    def _send_leg(self):
        x, y, yaw = self._legs.pop(0)
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = float(x), float(y)
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        req = ComputePathToPose.Goal(goal=goal, planner_id=self._planner_id, use_start=False)
        self._client.send_goal_async(req).add_done_callback(self._accepted)

    def _accepted(self, fut):
        handle = fut.result()
        if not handle.accepted:
            self._state = 'idle'
            return self._status('Nav2 is running but not active yet, so it refused. Check its terminal; '
                                'usually a wrong sim_ns. Use: ${nav2Cmd}', warn=True)
        handle.get_result_async().add_done_callback(self._planned)

    def _planned(self, fut):
        path = fut.result().result.path
        if not path.poses:
            self._state, self._legs = 'idle', []
            if self._pass > 1:
                return self._status(f'parked in {self._target} (no shorter correction found)')
            return self._status(f'Nav2 found no way into {self._target} (blocked, or too tight for the car)', warn=True)
        # The old lane route's speed limits / stop lines don't apply to this path.
        pts = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:]))
        self._ann_pub.publish(String(data=json.dumps({'length': round(length, 3), 'lanelets': [], 'stops': []})))
        self._path_len = length
        self._path_pub.publish(path)
        self._state = 'parking'
        self._status(f'parking into {self._target}: {len(pts)} poses, {length:.2f} m')

    def _status(self, text, warn=False):
        # One call site per severity: rclpy refuses to change a call site's severity
        # ("Logger severity cannot be changed between calls").
        if warn:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)
        self._status_pub.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
    node = ${className}()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C or SIGTERM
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
