#!/usr/bin/env python3
# =============================================================================
# lanelet2_map_server.py — "open a map and tell the car where to go"
# -----------------------------------------------------------------------------
# Loads a Lanelet2 map (sidecar YAML + .osm, see docs/LANELET2_NAV2_INTEGRATION.md),
# shows it, and plans lane-correct routes on it.
#
#   in   {sim_ns}/odom        nav_msgs/Odometry       route start (car pose)
#   in   {sim_ns}/goal_pose   geometry_msgs/PoseStamped  goal (sim click, block, RViz)
#   in   {sim_ns}/goal_node   std_msgs/String         goal by map node id, e.g. "10", or a
#                                                      parking stall, e.g. "P3" (lad_parking tag)
#                                                      (lanelets tagged <goal_tag>=id)
#   out  {sim_ns}/planned_path       nav_msgs/Path    latched — any follower block drives it
#   out  {sim_ns}/lanelet_map/markers  MarkerArray    latched — sim / RViz draw the map
#   out  {sim_ns}/route_info         std_msgs/String  JSON: ok, lanelets, length, reason
#   out  {sim_ns}/route_annotations  std_msgs/String  latched JSON, along the published path:
#        {length, lanelets:[{id, s0, s1, speed_limit m/s|null}],
#         stops:[{s, kind:'traffic_light'|'stop_sign', lanelet, x, y}]}
#        (s = metres along /planned_path; read by the Route Tracker block)
#   srv  ~/plan_route                nav_msgs/GetPlan start+goal → path (no publish)
#   out  {sim_ns}/parking_spots      std_msgs/String  latched JSON: {spots:[{name, kind,
#                                    center, entry, yaw}]} — read by the Park block
#   out  {sim_ns}/map                nav_msgs/OccupancyGrid  latched — lanes 0 (free), a
#                                    `grid_shoulder` band 70 (drivable, avoided), rest 100
#                                    (lethal); the static layer of the Nav2 costmaps
#   route_goals:=false               only serve the map (markers + grid) and ignore goals —
#                                    use with the Nav2 Planner block so only one node
#                                    publishes /planned_path
#
# Frame: map == odom == sim world (x = sim_x, y = -sim_z). The browser stamps
# /odom with page time, so only the pose is used — never the stamp.
# =============================================================================
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav_msgs.srv import GetPlan
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from lad_maps.map_io import canvas_id_from_ns, load_map, resolve_map_yaml
from lad_maps.routing import (_project, centerline_xy, lanelet_ranges, lanelets_ending_at, match_lanelet,
                              plan_route, route_polyline)


def _yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _has_orientation(q):
    # An all-zero quaternion (common for clicked goals) carries no heading.
    return abs(q.x) + abs(q.y) + abs(q.z) + abs(q.w) > 1e-6


# Area subtypes (Lanelet2 LaneletAndAreaTagging) in the Nav2 occupancy grid.
FREE_AREAS = {'parking', 'freespace'}
BLOCKED_AREAS = {'building', 'keepout', 'vegetation', 'traffic_island'}
AREA_COLORS = {
    'parking': (0.4, 0.75, 1.0, 1.0), 'freespace': (0.75, 0.75, 0.75, 0.9),
    'building': (0.6, 0.6, 0.65, 1.0), 'keepout': (1.0, 0.3, 0.3, 1.0),
    'vegetation': (0.3, 0.85, 0.35, 1.0), 'traffic_island': (1.0, 0.85, 0.3, 1.0),
}

DEFAULTS = {
    'map_yaml': '/maps/sdcs_city.yaml',
    'sim_ns': '',
    'frame_id': 'map',
    'heading_tolerance_deg': 60.0,
    'max_snap_distance': 0.6,
    'path_step': 0.05,
    'goal_tag': 'sdcs_to',
    'show_lanelet_ids': False,
    'route_goals': True,
    'publish_grid': True,
    'grid_resolution': 0.03,
    'grid_margin': 0.5,
    'grid_shoulder': 0.12,
}


class Lanelet2MapServer(Node):
    def __init__(self, node_name='lanelet2_map_server', defaults=None, **kwargs):
        """`defaults` overrides DEFAULTS (used by block-generated wrappers);
        launch-file / CLI parameters still take precedence over both."""
        super().__init__(node_name, **kwargs)

        for name, value in {**DEFAULTS, **(defaults or {})}.items():
            self.declare_parameter(name, value)

        gp = lambda n: self.get_parameter(n).value
        ns = str(gp('sim_ns')).rstrip('/')
        self._canvas_id = canvas_id_from_ns(ns)   # lets map_yaml be just a name
        self._frame = str(gp('frame_id'))
        self._heading_tol = math.radians(float(gp('heading_tolerance_deg')))
        self._max_snap = float(gp('max_snap_distance'))
        self._step = float(gp('path_step'))
        self._goal_tag = str(gp('goal_tag'))
        self._show_ids = bool(gp('show_lanelet_ids'))

        latched = QoSProfile(depth=1)
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
        latched.reliability = ReliabilityPolicy.RELIABLE
        self._path_pub = self.create_publisher(Path, f'{ns}/planned_path', latched)
        self._marker_pub = self.create_publisher(MarkerArray, f'{ns}/lanelet_map/markers', latched)
        self._info_pub = self.create_publisher(String, f'{ns}/route_info', 10)
        self._ann_pub = self.create_publisher(String, f'{ns}/route_annotations', latched)
        self._grid_pub = self.create_publisher(OccupancyGrid, f'{ns}/map', latched)
        self._spots_pub = self.create_publisher(String, f'{ns}/parking_spots', latched)
        self._route_goals = bool(gp('route_goals'))
        self._publish_grid_on = bool(gp('publish_grid'))
        self._grid_res = max(0.01, float(gp('grid_resolution')))
        self._grid_margin = float(gp('grid_margin'))
        self._grid_shoulder = max(0.0, float(gp('grid_shoulder')))

        self._pose = None   # (x, y, yaw) of the car
        self.create_subscription(Odometry, f'{ns}/odom', self._odom_cb, 10)
        self.create_subscription(PoseStamped, f'{ns}/goal_pose', self._goal_cb, 10)
        self.create_subscription(String, f'{ns}/goal_node', self._goal_node_cb, 10)
        self.create_service(GetPlan, '~/plan_route', self._plan_srv)

        self._map = None
        self._load(str(gp('map_yaml')))
        self.add_on_set_parameters_callback(self._on_params)

    # ── map ──────────────────────────────────────────────────────────────────
    def _load(self, yaml_path):
        try:
            loaded = load_map(resolve_map_yaml(yaml_path, self._canvas_id))
        except Exception as e:  # noqa: BLE001 — report any load failure, keep running
            self.get_logger().error(f'Could not load map {yaml_path}: {e}')
            return False
        self._map = loaded
        # Maps may name their own Go-To tag (editor maps: lad_to = junction names).
        if loaded.meta.get('goal_tag'):
            self._goal_tag = str(loaded.meta['goal_tag'])
        n = len(loaded.lmap.laneletLayer)
        self.get_logger().info(f'Loaded {loaded.osm_path}: {n} lanelets')
        for err in loaded.errors[:10]:
            self.get_logger().warn(f'routing graph: {err}')
        self._publish_markers()
        self._publish_grid()
        self._publish_spots()
        return True

    def _on_params(self, params):
        for p in params:
            if p.name == 'map_yaml':
                # Load after the parameter is accepted (don't block the callback).
                self._pending_map = str(p.value)
                self._reload_timer = self.create_timer(0.01, self._reload_once)
            elif p.name == 'heading_tolerance_deg':
                self._heading_tol = math.radians(float(p.value))
            elif p.name == 'max_snap_distance':
                self._max_snap = float(p.value)
            elif p.name == 'path_step':
                self._step = max(0.01, float(p.value))
            elif p.name == 'goal_tag':
                self._goal_tag = str(p.value)
            elif p.name == 'route_goals':
                self._route_goals = bool(p.value)
            elif p.name == 'grid_resolution':
                self._grid_res = max(0.01, float(p.value))
                self._reload_timer = self.create_timer(0.01, self._regrid_once)
            elif p.name == 'show_lanelet_ids':
                self._show_ids = bool(p.value)
                self._publish_markers()
            elif p.name not in ('use_sim_time',):
                return SetParametersResult(
                    successful=False,
                    reason=f"'{p.name}' is only read at startup - restart the node to apply it")
        return SetParametersResult(successful=True)

    def _reload_once(self):
        self._reload_timer.cancel()
        self.destroy_timer(self._reload_timer)
        self._load(self._pending_map)

    def _regrid_once(self):
        self._reload_timer.cancel()
        self.destroy_timer(self._reload_timer)
        self._publish_grid()

    def _publish_grid(self):
        """Rasterise the drivable map for Nav2.

        Lanelets a CAR may use (traffic rules canPass — not walkways, bicycle or
        bus lanes) are free; areas: parking/freespace free, building/keepout/
        vegetation/traffic_island lethal (they win even over a lane).
        """
        if self._map is None or not self._publish_grid_on:
            return
        import cv2
        import numpy as np
        polys = []
        for ll in self._map.lmap.laneletLayer:
            if not self._map.rules.canPass(ll):
                continue
            pts = [(p.x, p.y) for p in ll.leftBound] + [(p.x, p.y) for p in reversed(list(ll.rightBound))]
            if len(pts) >= 3:
                polys.append(np.array(pts, dtype=float))
        free_areas, blocked_areas = [], []
        for a in self._map.lmap.areaLayer:
            sub = a.attributes['subtype'] if 'subtype' in a.attributes else ''
            pts = np.array([(p.x, p.y) for p in a.outerBoundPolygon()], dtype=float)
            if len(pts) < 3:
                continue
            if sub in FREE_AREAS:
                free_areas.append(pts)
            elif sub in BLOCKED_AREAS:
                blocked_areas.append(pts)
        if not polys:
            return
        allp = np.vstack(polys + free_areas + blocked_areas)
        res, m = self._grid_res, self._grid_margin
        ox, oy = allp[:, 0].min() - m, allp[:, 1].min() - m
        w = int(np.ceil((allp[:, 0].max() + m - ox) / res))
        h = int(np.ceil((allp[:, 1].max() + m - oy) / res))
        cell = lambda p: np.round((p - [ox, oy]) / res).astype(np.int32)

        def fill(img, polygons, value):
            # One fillPoly call PER polygon: given a list, cv2 fills them as one
            # even-odd shape, so overlaps (junction connectors crossing each
            # other, a stall inside its lot) would be punched out as holes.
            for p in polygons:
                cv2.fillPoly(img, [cell(p)], value)

        drivable = np.zeros((h, w), dtype=np.uint8)
        fill(drivable, polys, 1)        # lanes
        fill(drivable, free_areas, 1)   # parking, freespace
        # Edges aren't walls: a shoulder band around lanes AND parking is
        # drivable but expensive, so a car overhanging a lane line (0.19 m car
        # in a 0.27 m lane) or a stall end (0.42 m car in a 0.41 m SDCS stall)
        # isn't 'in lethal space' for Nav2.
        k = int(round(self._grid_shoulder / res))
        shoulder = cv2.dilate(drivable, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))) if k else drivable
        img = np.full((h, w), 100, dtype=np.uint8)               # lethal
        img[shoulder > 0] = 70                                   # shoulder
        img[drivable > 0] = 0                                    # lanes + parking
        fill(img, blocked_areas, 100)   # building, keepout, vegetation, traffic_island
        grid = OccupancyGrid()
        grid.header.frame_id = self._frame
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = float(res)
        grid.info.width, grid.info.height = w, h
        grid.info.origin.position.x, grid.info.origin.position.y = float(ox), float(oy)
        grid.info.origin.orientation.w = 1.0
        grid.data = img.astype(np.int8).flatten().tolist()      # row 0 = lowest y, like OccupancyGrid
        self._grid_pub.publish(grid)
        free = int((img == 0).sum())
        self.get_logger().info(f'Occupancy grid {w}x{h} @ {res} m: {free * res * res:.2f} m² of lanes')

    def _publish_markers(self):
        if self._map is None:
            return
        stamp = self.get_clock().now().to_msg()

        def marker(mid, ns, mtype, rgba, width):
            m = Marker()
            m.header.frame_id = self._frame
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            # ROS 2 message fields reject ints — (1, 1, 0.3, 1) would crash.
            m.scale.x = float(width)
            m.color = ColorRGBA(r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3]))
            return m

        bounds = marker(0, 'bounds', Marker.LINE_LIST, (0.95, 0.95, 0.95, 1.0), 0.012)
        centers = marker(1, 'centerlines', Marker.LINE_LIST, (0.25, 0.65, 1.0, 0.8), 0.006)
        arrows = marker(2, 'direction', Marker.LINE_LIST, (0.25, 0.65, 1.0, 0.9), 0.008)
        texts = []
        for ll in self._map.lmap.laneletLayer:
            for bound in (ll.leftBound, ll.rightBound):
                pts = [(p.x, p.y) for p in bound]
                for a, b in zip(pts[:-1], pts[1:]):
                    bounds.points += [Point(x=a[0], y=a[1]), Point(x=b[0], y=b[1])]
            xy = centerline_xy(ll)
            for a, b in zip(xy[:-1], xy[1:]):
                centers.points += [Point(x=a[0], y=a[1]), Point(x=b[0], y=b[1])]
            # Chevron at the lanelet's middle showing the driving direction.
            i = len(xy) // 2
            if 0 < i < len(xy):
                yaw = math.atan2(xy[i][1] - xy[i - 1][1], xy[i][0] - xy[i - 1][0])
                tip = Point(x=xy[i][0], y=xy[i][1])
                for side in (+1, -1):
                    a = yaw + math.pi + side * math.radians(30)
                    arrows.points += [tip, Point(x=tip.x + 0.06 * math.cos(a), y=tip.y + 0.06 * math.sin(a))]
                if self._show_ids:
                    t = marker(1000 + len(texts), 'ids', Marker.TEXT_VIEW_FACING, (1, 1, 0.3, 1), 0.0)
                    t.scale.z = 0.08
                    t.pose.position = Point(x=tip.x, y=tip.y, z=0.05)
                    t.text = str(ll.id)
                    texts.append(t)
        # Areas (parking, building, …): one outline marker per subtype, + stall names.
        area_markers = {}
        for a in self._map.lmap.areaLayer:
            sub = a.attributes['subtype'] if 'subtype' in a.attributes else 'area'
            if sub not in area_markers:
                area_markers[sub] = marker(10 + len(area_markers), f'area_{sub}', Marker.LINE_LIST,
                                           AREA_COLORS.get(sub, (0.8, 0.8, 0.8, 0.9)), 0.01)
            ring = [(p.x, p.y) for p in a.outerBoundPolygon()]
            for p0, p1 in zip(ring, ring[1:] + ring[:1]):
                area_markers[sub].points += [Point(x=p0[0], y=p0[1]), Point(x=p1[0], y=p1[1])]
            if 'lad_parking' in a.attributes:
                t = marker(2000 + len(texts), 'parking_names', Marker.TEXT_VIEW_FACING, (0.4, 0.75, 1.0, 1.0), 0.0)
                t.scale.z = 0.07
                t.pose.position = Point(x=sum(p[0] for p in ring) / len(ring), y=sum(p[1] for p in ring) / len(ring), z=0.05)
                t.text = a.attributes['lad_parking']
                texts.append(t)
        msg = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        msg.markers = [clear, bounds, centers, arrows] + list(area_markers.values()) + texts
        self._marker_pub.publish(msg)

    # ── inputs ───────────────────────────────────────────────────────────────
    def _odom_cb(self, msg):
        p = msg.pose.pose
        self._pose = (p.position.x, p.position.y, _yaw_from_quat(p.orientation))

    def _goal_cb(self, msg):
        if not self._route_goals:
            return
        q = msg.pose.orientation
        yaw = _yaw_from_quat(q) if _has_orientation(q) else None
        self.get_logger().info(
            f'Goal pose ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})'
            + ('' if yaw is None else f' yaw {math.degrees(yaw):.0f}°'))
        self._route_and_publish((msg.pose.position.x, msg.pose.position.y, yaw))

    def _goal_node_cb(self, msg):
        if not self._route_goals:
            return
        self.get_logger().info(f'Goal node {msg.data.strip()!r}')
        if self._map is None:
            return self._report(False, reason='no map loaded')
        stall = self._parking(msg.data.strip())
        if stall is not None:
            # Drive to the lane spot beside the way in: the stall's own entry, or
            # — for a stall inside a parking lot (lad_lot) — the LOT's entrance.
            # Getting into the stall is the Park block's manoeuvre (Nav2).
            way_in = self._lot_of(stall) or stall
            ex, ey = (float(v) for v in way_in.attributes['lad_entry'].split(','))
            res = self._plan(self._pose, (ex, ey, None))
            if res:
                self._publish_path(*res)
            return None
        targets = lanelets_ending_at(self._map.lmap, self._goal_tag, msg.data.strip())
        if not targets:
            return self._report(False, reason=f"no lanelet with {self._goal_tag}={msg.data.strip()}")
        # Goal = end of whichever lanelet into that node gives the shortest route.
        best = None
        for ll in targets:
            res = self._plan(self._pose, None, goal_match=(ll, float('inf')), report=False)
            if res and (best is None or res[1] < best[1]):
                best = res
        if best is None:
            # Re-run one candidate with reporting on, to surface the actual reason.
            if self._plan(self._pose, None, goal_match=(targets[0], float('inf'))) is None:
                return None
            return self._report(False, reason=f'no route to node {msg.data.strip()}')
        self._publish_path(*best)

    def _publish_spots(self):
        """Every named parking area (lad_parking) with the pose a car parks in."""
        spots = []
        for a in self._map.lmap.areaLayer:
            if 'lad_parking' not in a.attributes:
                continue
            get = lambda k: a.attributes[k] if k in a.attributes else None
            xy = lambda k: [float(v) for v in get(k).split(',')] if get(k) else None
            spots.append({'name': get('lad_parking'), 'kind': get('lad_kind') or 'lot',
                          'center': xy('lad_center'), 'entry': xy('lad_entry'),
                          'yaw': float(get('lad_yaw')) if get('lad_yaw') else None})
        self._spots_pub.publish(String(data=json.dumps({'spots': sorted(spots, key=lambda x: x['name'])})))

    def _lot_of(self, stall):
        """The parking-lot area a stall belongs to (shared lad_lot tag), if it has an entrance."""
        if 'lad_lot' not in stall.attributes:
            return None
        lot = stall.attributes['lad_lot']
        for a in self._map.lmap.areaLayer:
            if (a.id != stall.id and 'lad_lot' in a.attributes and a.attributes['lad_lot'] == lot
                    and 'lad_parking' not in a.attributes and 'lad_entry' in a.attributes):
                return a
        return None

    def _parking(self, name):
        for a in self._map.lmap.areaLayer:
            if 'lad_parking' in a.attributes and a.attributes['lad_parking'] == name:
                return a
        return None

    def _plan_srv(self, req, resp):
        s, g = req.start.pose, req.goal.pose
        start = (s.position.x, s.position.y,
                 _yaw_from_quat(s.orientation) if _has_orientation(s.orientation) else None)
        if start[0] == 0.0 and start[1] == 0.0 and self._pose is not None:
            start = self._pose   # empty start → use the car's current pose
        goal = (g.position.x, g.position.y,
                _yaw_from_quat(g.orientation) if _has_orientation(g.orientation) else None)
        res = self._plan(start, goal)
        resp.plan = self._to_path(res[0]) if res else Path()
        resp.plan.header.frame_id = self._frame
        return resp

    # ── planning ─────────────────────────────────────────────────────────────
    def _plan(self, start, goal, goal_match=None, report=True):
        """→ (polyline Nx3, length, lanelet ids) or None (reason reported if `report`)."""
        def fail(reason):
            if report:
                self._report(False, reason=reason)
            return None

        if self._map is None:
            return fail('no map loaded')
        if start is None:
            return fail('no /odom yet — is the simulator running?')
        lmap, graph = self._map.lmap, self._map.graph
        s_match = match_lanelet(lmap, *start, max_heading_rad=self._heading_tol, max_dist=self._max_snap,
                                rules=self._map.rules)
        if s_match is None:
            return fail('car is not on a lane (or facing against traffic)')
        if goal_match is None:
            goal_match = match_lanelet(lmap, *goal, max_heading_rad=self._heading_tol,
                                       max_dist=self._max_snap, strict=False, rules=self._map.rules)
            if goal_match is None:
                return fail(f'goal ({goal[0]:.2f}, {goal[1]:.2f}) is not on a lane '
                            f'(farther than {self._max_snap} m from every lane)')
        g_ll, g_s = goal_match
        if math.isinf(g_s):
            xy = centerline_xy(g_ll)
            g_s = float(sum(math.hypot(*(b - a)) for a, b in zip(xy[:-1], xy[1:])))
        seq = plan_route(graph, s_match, (g_ll, g_s))
        if not seq:
            return fail('no route between those lanes')
        poly = route_polyline(seq, s_match[1], g_s, self._step)
        length = float(sum(math.hypot(*(b[:2] - a[:2])) for a, b in zip(poly[:-1], poly[1:])))
        return poly, length, [ll.id for ll in seq], self._annotate(seq, s_match[1], g_s, poly, length)

    def _route_and_publish(self, goal):
        res = self._plan(self._pose, goal)
        if res:
            self._publish_path(*res)

    def _to_path(self, poly):
        path = Path()
        path.header.frame_id = self._frame
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in poly:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z = math.sin(yaw / 2.0)
            ps.pose.orientation.w = math.cos(yaw / 2.0)
            path.poses.append(ps)
        return path

    def _annotate(self, seq, start_s, goal_s, poly, length):
        """Speed limits + stop lines along the route, in path arc length."""
        lanes, stops = [], []
        xy = poly[:, :2]
        for ll, s0, s1 in lanelet_ranges(seq, start_s, goal_s):
            limit = None
            if 'speed_limit' in ll.attributes:   # only explicit tags (defaults are city limits)
                try:
                    limit = round(float(self._map.rules.speedLimit(ll).speedLimit) / 3.6, 4)   # km/h → m/s
                except Exception:  # noqa: BLE001
                    limit = None
            lanes.append({'id': ll.id, 's0': round(s0, 3), 's1': round(s1, 3), 'speed_limit': limit})
            for reg in ll.regulatoryElements:
                sub = reg.attributes['subtype'] if 'subtype' in reg.attributes else ''
                kind = {'traffic_light': 'traffic_light', 'traffic_sign': 'stop_sign'}.get(sub)
                if not kind:
                    continue
                try:
                    line = reg.stopLine if kind == 'traffic_light' else next(iter(reg.refLines), None)
                except Exception:  # noqa: BLE001
                    line = None
                if line is not None and len(line):
                    mx = sum(p.x for p in line) / len(line)
                    my = sum(p.y for p in line) / len(line)
                    s, d, _ = _project(xy, mx, my)
                    if d > 0.5 or s <= 0.0:          # not on this path / already behind the car
                        continue
                else:
                    s, mx, my = s1, float(xy[-1][0]), float(xy[-1][1])
                stops.append({'s': round(s, 3), 'kind': kind, 'lanelet': ll.id,
                              'x': round(mx, 3), 'y': round(my, 3)})
        return {'length': round(length, 3), 'lanelets': lanes, 'stops': sorted(stops, key=lambda x: x['s'])}

    def _publish_path(self, poly, length, ids, annotations=None):
        self._path_pub.publish(self._to_path(poly))
        if annotations is not None:
            self._ann_pub.publish(String(data=json.dumps(annotations)))
        self._report(True, lanelets=ids, length=round(length, 3), points=len(poly))
        self.get_logger().info(f'Route: {len(ids)} lanelets, {length:.2f} m')

    def _report(self, ok, **info):
        info['ok'] = ok
        if not ok:
            self.get_logger().warn(f"Route failed: {info.get('reason')}")
        self._info_pub.publish(String(data=json.dumps(info)))


def main(args=None):
    rclpy.init(args=args)
    node = Lanelet2MapServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
