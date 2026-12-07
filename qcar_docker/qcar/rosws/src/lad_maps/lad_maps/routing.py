"""Lane-level routing on a Lanelet2 map — pure functions, no ROS.

    match_lanelet()  pose → (lanelet, arc position) on the lane the car is IN
    plan_route()     start match + goal match → list of lanelets
    route_polyline() lanelets → dense (x, y, yaw) path trimmed to start/goal
"""
import math

import numpy as np

import lanelet2
from lanelet2.core import BasicPoint2d


def centerline_xy(ll):
    """Lanelet centerline as an (N, 2) array (consecutive lanelets share end points)."""
    return np.array([[p.x, p.y] for p in ll.centerline], dtype=float)


def _arc_lengths(xy):
    seg = np.hypot(*np.diff(xy, axis=0).T)
    return np.concatenate([[0.0], np.cumsum(seg)])


def _project(xy, px, py):
    """Closest point on polyline → (arc position s, distance, segment tangent yaw)."""
    best = (math.inf, 0.0, 0.0)  # (dist, s, yaw)
    s_acc = 0.0
    for (x0, y0), (x1, y1) in zip(xy[:-1], xy[1:]):
        dx, dy = x1 - x0, y1 - y0
        L2 = dx * dx + dy * dy
        if L2 < 1e-12:
            continue
        t = min(1.0, max(0.0, ((px - x0) * dx + (py - y0) * dy) / L2))
        cx, cy = x0 + t * dx, y0 + t * dy
        d = math.hypot(px - cx, py - cy)
        if d < best[0]:
            best = (d, s_acc + t * math.sqrt(L2), math.atan2(dy, dx))
        s_acc += math.sqrt(L2)
    return best[1], best[0], best[2]


def _angle_diff(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def match_lanelet(lmap, x, y, yaw=None, max_heading_rad=math.radians(60), max_dist=0.6, k=12,
                  strict=True, rules=None):
    """Lanelet the pose is driving IN, as (lanelet, s) — or None.

    Nearest-by-distance alone would often pick the opposite-direction lane (they
    are only a lane width apart), so candidates whose centerline direction
    differs from `yaw` by more than `max_heading_rad` are rejected. yaw=None
    (e.g. a clicked goal without orientation) skips the heading check.

    strict=False (goals): heading only *prefers* a lane — if no lane matches
    it, fall back to the nearest lane. A ROS 2 PoseStamped defaults to the
    identity quaternion (= facing +x), so most goals carry an accidental yaw.
    The car's own start pose stays strict: driving against traffic is an error.

    rules: traffic rules — skip lanelets the car may not use (walkways,
    crosswalks, bicycle lanes…), which aren't in the vehicle routing graph.
    """
    best = None
    nearest = None
    for dist, ll in lanelet2.geometry.findNearest(lmap.laneletLayer, BasicPoint2d(x, y), k):
        if dist > max_dist or (rules is not None and not rules.canPass(ll)):
            continue
        xy = centerline_xy(ll)
        s, d, tangent = _project(xy, x, y)
        if nearest is None or d < nearest[0]:
            nearest = (d, ll, s)
        if yaw is not None and _angle_diff(tangent, yaw) > max_heading_rad:
            continue
        score = d + (0.0 if yaw is None else 0.05 * _angle_diff(tangent, yaw))
        if best is None or score < best[0]:
            best = (score, ll, s)
    if best is None and not strict:
        best = nearest
    return None if best is None else (best[1], best[2])


def _length(ll):
    return float(_arc_lengths(centerline_xy(ll))[-1])


def plan_route(graph, start, goal):
    """Shortest lanelet sequence from start=(ll, s) to goal=(ll, s), or None.

    Same lanelet with the goal BEHIND the start means going around the block:
    route from each successor back to that lanelet and keep the shortest.
    """
    (s_ll, s_s), (g_ll, g_s) = start, goal
    if s_ll.id == g_ll.id and g_s >= s_s:
        return [s_ll]
    if s_ll.id != g_ll.id:
        route = graph.getRoute(s_ll, g_ll)
        return list(route.shortestPath()) if route else None
    best = None
    for nxt in graph.following(s_ll):
        if nxt.id == g_ll.id:
            seq = [s_ll, g_ll]
        else:
            route = graph.getRoute(nxt, g_ll)
            if not route:
                continue
            seq = [s_ll] + list(route.shortestPath())
        length = sum(_length(ll) for ll in seq)
        if best is None or length < best[0]:
            best = (length, seq)
    return None if best is None else best[1]


def route_polyline(lanelets, start_s, goal_s, step=0.05):
    """Concatenated centerlines, trimmed to [start_s on first, goal_s on last],
    resampled every `step` m → (N, 3) array of x, y, yaw."""
    xy = centerline_xy(lanelets[0])
    for ll in lanelets[1:]:
        nxt = centerline_xy(ll)
        xy = np.vstack([xy, nxt[1:]])   # shared junction point, don't duplicate
    s = _arc_lengths(xy)
    goal_abs = s[-1] - _length(lanelets[-1]) + goal_s
    lo, hi = max(0.0, start_s), min(s[-1], goal_abs)
    if hi - lo < 1e-6:
        hi = min(s[-1], lo + step)
    samples = np.arange(lo, hi, step)
    samples = np.append(samples, hi)
    xs = np.interp(samples, s, xy[:, 0])
    ys = np.interp(samples, s, xy[:, 1])
    yaw = np.arctan2(np.gradient(ys), np.gradient(xs)) if len(samples) > 1 else np.zeros(1)
    return np.column_stack([xs, ys, yaw])


def lanelet_ranges(lanelets, start_s, goal_s):
    """[(lanelet, s0, s1)] — where each route lanelet lies along the trimmed path
    returned by route_polyline (path arc length, starting at 0 at the car)."""
    out, offset = [], -start_s
    for i, ll in enumerate(lanelets):
        L = _length(ll)
        s0, s1 = max(0.0, offset), offset + (goal_s if i == len(lanelets) - 1 else L)
        out.append((ll, s0, max(s0, s1)))
        offset += L
    return out


def lanelets_ending_at(lmap, tag, value):
    """Lanelets whose attribute `tag` equals `value` (e.g. sdcs_to = '10')."""
    return [ll for ll in lmap.laneletLayer
            if tag in ll.attributes and ll.attributes[tag] == str(value)]
