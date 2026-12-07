// =============================================================================
// sdcs_roadmap.js
// Generator for the `sdcsRoadmap` RosFlow node (one ROS 2 code -> one file).
//
// Drives the QCar around Quanser's Self-Driving Car Studio (SDCS) right-hand
// traffic roadmap like vehicle_control.py: the student gives a node sequence
// (e.g. 10, 4, 20, 10) and the node generates the real curved path through the
// graph (arc + line segments via SCSPath, shortest path via A*), publishes it on
// /planned_path, and follows it on /cmd_vel using the car's pose from /odom.
//
// The controllers are NOT hard-coded: they come from blocks wired into the
// node's input handles (resolved by `resolveFollowerInputs`, path_follower.js):
//   steering      ← Stanley Controller (k, softening, max steering, wheelbase)
//                   or Pure Pursuit (lookahead). Nothing → built-in pure pursuit.
//   speed         ← PID Controller (Kp, Ki, Kd, output + integral limits).
//                   Nothing → open loop (cmd = v_ref).
//   speedRef      ← Numeric Setpoint (value) or Constant Float (subscribes its
//                   Float32 topic, so v_ref can change at runtime).
//   lookahead     ← Numeric Setpoint / Constant Float value.
//   goalTolerance ← Numeric Setpoint / Constant Float value.
//   stop          ← any number of nodes publishing std_msgs/Bool (Obstacle
//                   Detector, a camera stop-sign detector, a manual /stop...).
//                   The car halts while ANY stop topic reads True.
// Every block stays its own ROS node; this one only takes their parameters or
// subscribes to their topics, so the whole set can go into one launch file.
//
// The roadmap graph (node poses + edges + turn radii) is embedded verbatim from
// hal/products/mats.py (right-hand traffic), and SCSPath / RoadMap are trimmed
// copies of hal/utilities/path_planning.py — so the path matches the real lab.
//
// Frame: the simulator publishes /odom as (x = sim_x, y = -sim_z, theta = yaw).
// The roadmap is its own metric frame; x_offset/y_offset/yaw_offset (params)
// align the published path onto the sim — defaults centre the roadmap at the
// origin so it sits on the cityscape floor. Tune them live if it looks shifted.
// =============================================================================

import { pascalCase, enforceWorkspace } from "./utils";
import { SDCS_M_PER_PX, SDCS_ROADMAP_CENTER } from "../../../config/sdcsMat";
import {
  finite,
  resolveFollowerInputs,
  followerSettings,
  followerHeaderLines,
  followerClassPython,
  FOLLOWER_INPUT_HANDLES,
  FOLLOWER_IMPORTS_PY,
  FOLLOWER_HELPERS_PY,
} from "./path_follower";

// Roadmap centre (mean of the scaled node coords) — subtracted by default so the
// path is centred on the floor image (which is centred at the sim origin).
// Scaled to LAD's real mat (config/sdcsMat.js), like the roadmap itself.
const ROADMAP_CENTER_X = SDCS_ROADMAP_CENTER.x;
const ROADMAP_CENTER_Y = SDCS_ROADMAP_CENTER.y;

// The SDCS block shares its input handles with every follower block.
export const resolveSdcsInputs = resolveFollowerInputs;
export const SDCS_INPUT_HANDLES = FOLLOWER_INPUT_HANDLES;

export function generateSdcsRoadmapCode(d, inputs = {}) {
  if (!d) return "";

  const {
    nodeName     = "sdcs_roadmap",
    nodeSequence = "10, 4, 20, 10",
    odomTopic    = "/odom",
    pathTopic    = "/planned_path",
    cmdVelTopic  = "/cmd_vel",
    xOffset      = -ROADMAP_CENTER_X,
    yOffset      = -ROADMAP_CENTER_Y,
    yawOffset    = 0.0,
  } = d;

  const settings = followerSettings(d, inputs, { lookahead: 0.5 });
  const { ctx } = settings;
  const nsOdom = enforceWorkspace(odomTopic, ctx);
  const nsPath = enforceWorkspace(pathTopic, ctx);
  const nsCmd  = enforceWorkspace(cmdVelTopic, ctx);

  const className = pascalCase(nodeName);

  // Sanitize the sequence to a clean python int list literal.
  const seq = String(nodeSequence)
    .split(/[,\s]+/)
    .map((s) => parseInt(s, 10))
    .filter((n) => Number.isInteger(n));
  const seqLiteral = `[${(seq.length ? seq : [10, 4, 20, 10]).join(", ")}]`;

  const num = (v, def) => (finite(v) ?? def).toFixed(4);

  const extraParamsPy = `        # ── route + roadmap → sim frame alignment ───────────────────────────
        self.declare_parameter('node_sequence', ${seqLiteral})
        self.declare_parameter('x_offset',       ${num(xOffset, -ROADMAP_CENTER_X)})
        self.declare_parameter('y_offset',       ${num(yOffset, -ROADMAP_CENTER_Y)})
        self.declare_parameter('yaw_offset',     ${num(yawOffset, 0.0)})
`;
  const pathInitPy = `        # Build the roadmap path through the requested node sequence.
        self._set_waypoints(sdcs_waypoints(
            list(gp('node_sequence')), float(gp('x_offset')), float(gp('y_offset')),
            float(gp('yaw_offset')), self.get_logger()))`;

  const classPy = followerClassPython({
    className, nodeName, nsOdom, nsPath, nsCmd, settings,
    pathMode: "roadmap", extraParamsPy, pathInitPy,
  });

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# SDCS Roadmap Follower (right-hand traffic) — drives a node sequence
# Sequence : ${seqLiteral}   (change it to route differently, e.g. [9, 2, 4, 6])
# Pose  in : ${odomTopic}        (nav_msgs/Odometry)
# Path out : ${pathTopic}  (nav_msgs/Path)
# Drive    : ${cmdVelTopic}      (geometry_msgs/Twist)
${followerHeaderLines(settings)}
# Embeds the real SDCSRoadMap graph + SCSPath + A* from Quanser's mats.py.
# Every tuning value is a ROS parameter, so a launch file can override it.
# =============================================================================

import math
import heapq
import numpy as np

${FOLLOWER_IMPORTS_PY}


# ── geometry helpers (from pal.utilities.math) ──────────────────────────────
def wrap_to_pi(th):
    th = th % (2 * math.pi)
    th = (th + 2 * math.pi) % (2 * math.pi)
    if th > math.pi:
        th -= 2 * math.pi
    return th


def wrap_to_2pi(th):
    return ((th % (2 * math.pi)) + 2 * math.pi) % (2 * math.pi)


def signed_angle(v1, v2):
    v1 = np.asarray(v1).reshape(-1)
    v2 = np.asarray(v2).reshape(-1)
    return wrap_to_pi(math.atan2(float(v2[1]), float(v2[0]))
                      - math.atan2(float(v1[1]), float(v1[0])))


# ── SCSPath: straight-curve-straight path between two poses (from path_planning.py) ──
def scs_path(start_pose, end_pose, radius, step=0.01):
    p1 = start_pose[:2, :]
    th1 = start_pose[2, 0]
    p2 = end_pose[:2, :]
    th2 = end_pose[2, 0]

    t1 = np.array([[math.cos(th1)], [math.sin(th1)]])
    t2 = np.array([[math.cos(th2)], [math.sin(th2)]])
    direction = 1 if signed_angle(t1, p2 - p1) > 0 else -1

    n1 = radius * np.array([[-t1[1, 0]], [t1[0, 0]]]) * direction
    n2 = radius * np.array([[-t2[1, 0]], [t2[0, 0]]]) * direction

    tol = 0.01
    if abs(wrap_to_pi(th2 - th1)) < tol:
        v = p2 - p1
        v_uv = v / np.linalg.norm(v)
        if 1 - abs(np.dot(t1.squeeze(), v_uv.squeeze())) < tol:
            c = p2 + n1
        else:
            return None, None
    elif abs(wrap_to_pi(th2 - th1 + math.pi)) < tol:
        v = (p2 + 2 * n2) - p1
        v_uv = v / np.linalg.norm(v)
        if 1 - abs(np.dot(t1.squeeze(), v_uv.squeeze())) < tol:
            s = np.dot(t1.squeeze(), v.squeeze())
            c = p1 + n1 if s < tol else p2 + n2
        else:
            return None, None
    else:
        d1 = p1 + n1
        d2 = p2 + n2
        A = np.hstack((t1, -t2))
        b = d2 - d1
        try:
            alpha, beta = np.linalg.solve(A, b)
        except np.linalg.LinAlgError:
            return None, None
        if alpha >= -tol and beta <= tol:
            c = d1 + alpha * t1
        else:
            return None, None

    b1 = c - n1
    b2 = c - n2

    line1 = np.empty((2, 0))
    line1_length = np.linalg.norm(b1 - p1)
    if line1_length > step:
        ds = step / line1_length
        s = ds
        while s < 1:
            line1 = np.hstack((line1, p1 + s * (b1 - p1)))
            s += ds

    arc = np.empty((2, 0))
    ang_dist = wrap_to_2pi(direction * signed_angle(b1 - c, b2 - c))
    arc_length = abs(ang_dist * radius)
    if arc_length > step:
        start_angle = math.atan2(b1[1, 0] - c[1, 0], b1[0, 0] - c[0, 0])
        dth = (2 * math.pi / (math.pi * 2 * radius)) * step
        s = dth
        while s < ang_dist:
            th = start_angle + s * direction
            arc = np.hstack((arc, c + np.array([[math.cos(th)], [math.sin(th)]]) * radius))
            s += dth

    line2 = np.empty((2, 0))
    line2_length = np.linalg.norm(b2 - p2)
    if line2_length > step:
        ds = step / line2_length
        s = ds
        while s < 1:
            line2 = np.hstack((line2, b2 + s * (p2 - b2)))
            s += ds

    path = np.hstack((line1, arc, line2))
    return path, line1_length + arc_length + line2_length


# ── minimal RoadMap with A* (from path_planning.py) ─────────────────────────
class _RMNode:
    def __init__(self, pose):
        self.pose = np.array(pose, dtype=float).reshape(3, 1)
        self.out_edges = []


class _RMEdge:
    def __init__(self, a, b):
        self.from_node = a
        self.to_node = b
        self.waypoints = None
        self.length = None


class RoadMap:
    def __init__(self):
        self.nodes = []
        self.edges = []

    def add_node(self, pose):
        self.nodes.append(_RMNode(pose))

    def add_edge(self, i, j, radius):
        a, b = self.nodes[i], self.nodes[j]
        e = _RMEdge(a, b)
        pts, length = scs_path(a.pose, b.pose, radius, step=0.01)
        e.waypoints, e.length = pts, length
        self.edges.append(e)
        a.out_edges.append(e)

    def _heuristic(self, n, goal):
        return float(np.linalg.norm(goal.pose[:2, :] - n.pose[:2, :]))

    def find_shortest_path(self, start, goal):
        start_n, goal_n = self.nodes[start], self.nodes[goal]
        if start_n is goal_n:
            return None
        counter = 0
        open_set = [(self._heuristic(start_n, goal_n), counter, start_n)]
        g = {n: float('inf') for n in self.nodes}
        g[start_n] = 0.0
        came = {n: None for n in self.nodes}
        closed = set()
        while open_set:
            current = heapq.heappop(open_set)[2]
            if current is goal_n:
                path = goal_n.pose[:2, :]
                node = goal_n
                while True:
                    node, edge = came[node]
                    path = np.hstack((node.pose[:2, :], edge.waypoints, path))
                    if came[node] is None:
                        break
                return path
            closed.add(current)
            for edge in current.out_edges:
                nb = edge.to_node
                if nb in closed or edge.length is None:
                    continue
                tentative = g[current] + edge.length
                if tentative < g[nb]:
                    came[nb] = (current, edge)
                    g[nb] = tentative
                    counter += 1
                    heapq.heappush(open_set, (tentative + self._heuristic(nb, goal_n), counter, nb))
        return None

    def generate_path(self, sequence):
        path = np.empty((2, 0))
        for i in range(len(sequence) - 1):
            seg = self.find_shortest_path(sequence[i], sequence[i + 1])
            if seg is None:
                return None
            path = np.hstack((path, seg[:, :-1]))
        return path


def build_sdcs_roadmap():
    """SDCS right-hand-traffic roadmap (verbatim from mats.py)."""
    scale, x_off, y_off = ${SDCS_M_PER_PX.toFixed(8)}, 1134, 2363   # m/px: Quanser 0.002035 × LAD mat scale
    pi = math.pi
    hp = pi / 2
    inner = 305.5 * scale
    outer = 438 * scale
    circle = 333 * scale
    oneway = 350 * scale
    kink = 375 * scale

    node_poses = [
        [1134, 2299, -hp], [1266, 2323, hp], [1688, 2896, 0], [1688, 2763, pi],
        [2242, 2323, hp], [2109, 2323, -hp], [1632, 1822, pi], [1741, 1955, 0],
        [766, 1822, pi], [766, 1955, 0], [504, 2589, -42 * pi / 180],
        [1134, 1300, -hp], [1134, 1454, -hp], [1266, 1454, hp], [2242, 905, hp],
        [2109, 1454, -hp], [1580, 540, -80.6 * pi / 180], [1854.4, 814.5, -9.4 * pi / 180],
        [1440, 856, -138 * pi / 180], [1523, 958, 42 * pi / 180], [1134, 153, pi],
        [1134, 286, 0], [159, 905, -hp], [291, 905, hp],
    ]
    edges = [
        [0, 2, outer], [1, 7, inner], [1, 8, outer], [2, 4, outer], [3, 1, inner],
        [4, 6, outer], [5, 3, inner], [6, 0, outer], [6, 8, 0], [7, 5, inner],
        [8, 10, oneway], [9, 0, inner], [9, 7, 0], [10, 1, inner], [10, 2, inner],
        [1, 13, 0], [4, 14, 0], [6, 13, inner], [7, 14, outer], [8, 23, inner],
        [9, 13, outer], [11, 12, 0], [12, 0, 0], [12, 7, outer], [12, 8, inner],
        [13, 19, inner], [14, 16, circle], [14, 20, circle], [15, 5, outer],
        [15, 6, inner], [16, 17, circle], [16, 18, inner], [17, 15, inner],
        [17, 16, circle], [17, 20, circle], [18, 11, kink], [19, 17, inner],
        [20, 22, outer], [21, 16, inner], [22, 9, outer], [22, 10, outer], [23, 21, inner],
    ]
    rm = RoadMap()
    for px, py, th in node_poses:
        rm.add_node([scale * (px - x_off), scale * (y_off - py), th])
    for cfg in edges:
        rm.add_edge(*cfg)
    return rm


def sdcs_waypoints(seq, xo, yo, ya, logger):
    """Path through the node sequence, rotated (yaw_offset) then translated
    (x/y offset) into the sim frame."""
    raw = build_sdcs_roadmap().generate_path(seq)
    if raw is None or raw.shape[1] == 0:
        logger.error(f'No path through node sequence {seq}!')
        return []
    cos_a, sin_a = math.cos(ya), math.sin(ya)
    pts = [(cos_a * float(raw[0, i]) - sin_a * float(raw[1, i]) + xo,
            sin_a * float(raw[0, i]) + cos_a * float(raw[1, i]) + yo)
           for i in range(raw.shape[1])]
    logger.info(f'SDCS path: {len(pts)} points through {seq}')
    return pts


${FOLLOWER_HELPERS_PY}


${classPy}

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
