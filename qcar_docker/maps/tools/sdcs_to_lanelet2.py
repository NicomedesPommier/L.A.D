#!/usr/bin/env python3
"""Generate the SDCS city Lanelet2 map from Quanser's SDCSRoadMap.

Each directed roadmap edge (one driving lane, right-hand traffic) becomes one
lanelet: its curved centerline comes straight from Quanser's SCSPath waypoints
and the left/right bounds are that centerline offset by half a lane width.

Connectivity is what makes this a routable map: at every roadmap node, all
lanelets arriving and leaving share the SAME two boundary Point objects, which
is exactly how Lanelet2 decides "lanelet B follows lanelet A". No manual
successor bookkeeping is needed.

Frame: the map is written in the simulator's odom frame (x = sim_x,
y = -sim_z), i.e. the roadmap shifted by the same offset the SDCS Roadmap block
uses to centre it on the cityscape floor. Lanelet2 stores lat/lon, so a
projector + origin (also written to the sidecar YAML) maps it back to metres.

Run inside the ROS container (needs lanelet2 + numpy):
    python3 sdcs_to_lanelet2.py --quanser /path/to/Quanser/libraries/python \
        --out /maps/sdcs_city.osm
"""
import argparse
import math
import os
import sys

import numpy as np

import lanelet2
from lanelet2.core import AttributeMap, Area, Lanelet, LaneletMap, LineString3d, Point3d, getId
from lanelet2.io import Origin

# LAD's real mat vs Quanser's print: Quanser's coordinates are its 2400x3049 px
# print at 0.002035 m/px (4.884 x 6.205 m); LAD's mat measures 6.08048 m and
# 6.12974 m along its two long sides, so everything — lanes, lane width, parking,
# floor — is scaled uniformly by their mean / 6.205. Keep it equal to
# SDCS_MAT_SCALE in AVEDU/avedu/src/config/sdcsMat.js (override with --scale).
MAT_SCALE = 0.983902

# Shift that centres the roadmap on the SDCS cityscape floor (unscaled Quanser
# metres) — matches SDCS_ROADMAP_CENTER in AVEDU/avedu/src/config/sdcsMat.js.
ROADMAP_CENTER = (0.135, 1.706)

# Quanser's inner/outer lane radii differ by (438 - 305.5) * 0.002035 m: the
# distance between the two lane centres of a two-way street = one lane width.
LANE_WIDTH = round((438 - 305.5) * 0.002035, 3)   # ≈ 0.27 m

# Projection origin. Any fixed lat/lon works for a ~5 m map; it only has to be
# the same when writing and loading (the map server reads it from the YAML).
ORIGIN_LAT, ORIGIN_LON = 0.0, 0.0

DECIMATE_M = 0.08   # keep a bound point roughly every 8 cm along each lane

# ── Parking stalls ──────────────────────────────────────────────────────────
# Measured from the SDCS floor image (AVEDU sim/assets/sdcs_cityscape.png): stall
# lines found with a morphological top-hat + Hough transform. That image is exactly
# Quanser's mat: Quanser's roadmap coordinates are pixels of its 2400x3049 cityscape
# print at 0.002035 m/px (mats.py), so the mat is 4.884 x 6.205 m, and its centre is
# ROADMAP_CENTER (to 1 mm). Our render was registered onto that rectangle.
# Each stall: corners in px, the first two = the ROAD-SIDE edge (entry).
FLOOR_PX, FLOOR_M = (681, 865), (2400 * 0.002035, 3049 * 0.002035)
PARKING_STALLS_PX = [
    # bay at the bottom of the left block — 3 perpendicular stalls, open to the north
    ('P1', 'perpendicular', [(147.7, 414.5), (184.0, 414.5), (184.0, 475.4), (147.8, 475.4)]),
    ('P2', 'perpendicular', [(184.0, 414.5), (221.0, 414.5), (221.0, 475.4), (184.0, 475.4)]),
    ('P3', 'perpendicular', [(221.0, 414.5), (258.1, 414.5), (258.1, 475.4), (221.0, 475.4)]),
    # inside the lot, against the S-road's curb — 2 angled stalls entered from the
    # lot aisle (north-west end), nose ending toward the curb
    ('P4', 'angled', [(279.0, 233.6), (302.9, 207.6), (341.9, 247.6), (317.9, 277.6)]),
    ('P5', 'angled', [(302.9, 207.6), (330.9, 182.6), (370.9, 226.6), (341.9, 247.6)]),
    # bottom-left outer road — 2 parallel spaces against the curb
    ('P6', 'parallel', [(58.2, 681.2), (129.1, 747.1), (105.2, 772.1), (35.2, 705.2)]),
    ('P7', 'parallel', [(129.1, 747.1), (202.0, 811.9), (179.1, 834.9), (105.2, 772.1)]),
]
# The parking LOT around those stalls (dark asphalt inside the left block),
# segmented from the same image; its west side is the open
# entrance from the outer road. Without it the bay stalls P1–P3 aren't
# reachable from any lane in the Nav2 grid.
PARKING_LOT_PX = [(154.0, 119.5), (129.0, 137.5), (119.0, 166.5), (112.0, 167.5), (112.0, 345.5), (119.0, 346.5), (119.1, 413.5),
                  (148.0, 414.5), (148.1, 474.4), (257.0, 474.4), (257.0, 414.5), (284.9, 413.5), (285.9, 354.5), (302.9, 301.5),
                  (325.9, 268.6), (397.9, 202.6), (320.9, 117.6)]
PARKING_LOT_ENTRANCE_PX = (112.0, 256.6)      # middle of the open west side
LOT_STALLS = {'P1', 'P2', 'P3', 'P4', 'P5'}  # stalls inside that lot


def px_to_map(u, v):
    """Floor-image pixel → map frame (x = sim_x, y = -sim_z)."""
    return ((u / FLOOR_PX[0] - 0.5) * FLOOR_M[0] * MAT_SCALE,
            (0.5 - v / FLOOR_PX[1]) * FLOOR_M[1] * MAT_SCALE)


def add_parking(lmap):
    """Lanelet2 parking areas (type=multipolygon, subtype=parking), one per stall.

    Extra lad_* tags let tools use the stall without re-deriving its geometry:
    centre, entry (middle of the road-side edge), and yaw = the direction a car
    faces when parked (into the stall; along the curb for parallel spaces).
    """
    lot = [Point3d(getId(), *px_to_map(u, v), 0.0) for u, v in PARKING_LOT_PX]
    lmap.add(Area(getId(), [LineString3d(getId(), lot + [lot[0]], AttributeMap({'type': 'area_outline'}))], [],
                  AttributeMap({'type': 'multipolygon', 'subtype': 'parking', 'location': 'urban',
                                'lad_kind': 'lot', 'lad_lot': 'left_block',
                                'lad_entry': '{:.3f},{:.3f}'.format(*px_to_map(*PARKING_LOT_ENTRANCE_PX))})))
    for name, kind, corners_px in PARKING_STALLS_PX:
        c = [px_to_map(u, v) for u, v in corners_px]
        pts = [Point3d(getId(), x, y, 0.0) for x, y in c]
        cx, cy = sum(x for x, _ in c) / 4, sum(y for _, y in c) / 4
        ex, ey = (c[0][0] + c[1][0]) / 2, (c[0][1] + c[1][1]) / 2
        if kind == 'parallel':
            yaw = math.atan2(c[1][1] - c[0][1], c[1][0] - c[0][0])        # along the curb
        else:
            yaw = math.atan2(cy - ey, cx - ex)                            # nose into the stall
        ring = LineString3d(getId(), pts + [pts[0]], AttributeMap({'type': 'parking_space_outline'}))
        lmap.add(Area(getId(), [ring], [], AttributeMap({
            'type': 'multipolygon', 'subtype': 'parking', 'location': 'urban',
            'lad_parking': name, 'lad_kind': kind,
            'lad_center': f'{cx:.3f},{cy:.3f}', 'lad_entry': f'{ex:.3f},{ey:.3f}', 'lad_yaw': f'{yaw:.4f}',
            **({'lad_lot': 'left_block'} if name in LOT_STALLS else {}),
        })))


def make_projector(origin):
    """LocalCartesian when available (flat x/y metres), else UTM."""
    proj = getattr(lanelet2.projection, "LocalCartesianProjector", None)
    if proj is not None:
        return proj(origin), "local_cartesian"
    return lanelet2.projection.UtmProjector(origin), "utm"


def decimate(wp, step):
    """Keep ~one waypoint per `step` metres (always the first and last)."""
    keep = [0]
    acc = 0.0
    for i in range(1, wp.shape[1]):
        acc += float(np.hypot(*(wp[:, i] - wp[:, i - 1])))
        if acc >= step:
            keep.append(i)
            acc = 0.0
    if keep[-1] != wp.shape[1] - 1:
        keep.append(wp.shape[1] - 1)
    return wp[:, keep]


def left_normal(wp):
    """Unit normal pointing LEFT of the driving direction at each waypoint."""
    d = np.gradient(wp, axis=1)
    n = np.vstack([-d[1], d[0]])
    return n / np.maximum(np.linalg.norm(n, axis=0), 1e-9)


def build(quanser_path):
    sys.path.insert(0, quanser_path)
    from hal.products.mats import SDCSRoadMap   # noqa: E402  (Quanser lib)

    roadmap = SDCSRoadMap(leftHandTraffic=False, useSmallMap=False)
    cx, cy = ROADMAP_CENTER
    s = MAT_SCALE
    half = LANE_WIDTH * s / 2.0

    # Shared boundary points per roadmap node: (left, right) w.r.t. its heading.
    node_pts = []
    for nid, node in enumerate(roadmap.nodes):
        x, y, th = (float(v) for v in node.pose.ravel())
        x, y = (x - cx) * s, (y - cy) * s
        lx, ly = -math.sin(th), math.cos(th)
        attrs = AttributeMap({"sdcs_node": str(nid)})
        node_pts.append((
            Point3d(getId(), x + lx * half, y + ly * half, 0.0, attrs),
            Point3d(getId(), x - lx * half, y - ly * half, 0.0, attrs),
        ))

    lmap = LaneletMap()
    for edge in roadmap.edges:
        a = roadmap.nodes.index(edge.fromNode)
        b = roadmap.nodes.index(edge.toNode)
        wp = decimate(edge.waypoints, DECIMATE_M)
        wp = (wp - np.array([[cx], [cy]])) * s
        n = left_normal(wp)
        inner = range(1, wp.shape[1] - 1)   # endpoints are the shared node points
        left = [node_pts[a][0]] + [Point3d(getId(), *(wp[:, i] + n[:, i] * half), 0.0) for i in inner] + [node_pts[b][0]]
        right = [node_pts[a][1]] + [Point3d(getId(), *(wp[:, i] - n[:, i] * half), 0.0) for i in inner] + [node_pts[b][1]]
        bound = {"type": "line_thin", "subtype": "solid"}
        ll = Lanelet(
            getId(),
            LineString3d(getId(), left, AttributeMap(bound)),
            LineString3d(getId(), right, AttributeMap(bound)),
            AttributeMap({
                "type": "lanelet",
                "subtype": "road",
                "location": "urban",
                "one_way": "yes",
                "participant:vehicle": "yes",
                "sdcs_from": str(a),
                "sdcs_to": str(b),
            }),
        )
        lmap.add(ll)
    add_parking(lmap)
    return roadmap, lmap


def validate(roadmap, path, projector):
    """Reload the written file and check routing against Quanser's planner."""
    lmap = lanelet2.io.load(path, projector)
    rules = lanelet2.traffic_rules.create(
        lanelet2.traffic_rules.Locations.Germany, lanelet2.traffic_rules.Participants.Vehicle)
    graph = lanelet2.routing.RoutingGraph(lmap, rules)

    errors = graph.checkValidity()
    lanelets = list(lmap.laneletLayer)
    dead_ends = [ll.id for ll in lanelets if not graph.following(ll)]
    no_entry = [ll.id for ll in lanelets if not graph.previous(ll)]
    parking = sorted(a.attributes['lad_parking'] for a in lmap.areaLayer if 'lad_parking' in a.attributes)
    print(f"parking areas: {len(parking)} ({', '.join(parking)})")
    print(f"lanelets: {len(lanelets)}  routing errors: {len(errors)}  "
          f"dead ends: {len(dead_ends)}  unreachable entries: {len(no_entry)}")
    for e in errors[:5]:
        print("  routing error:", e)

    # Route node A → node B two ways and compare lengths.
    by_edge = {(ll.attributes["sdcs_from"], ll.attributes["sdcs_to"]): ll for ll in lanelets}
    starts = {}
    for (a, _b), ll in by_edge.items():
        starts.setdefault(a, ll)
    ok = True
    for a, b in [(10, 4), (4, 20), (20, 10), (0, 23), (11, 5)]:
        q = roadmap.find_shortest_path(roadmap.nodes[a], roadmap.nodes[b])
        q_len = float(np.sum(np.hypot(*np.diff(q, axis=1)))) * MAT_SCALE if q is not None else float("nan")
        # Lanelet route: from any lanelet leaving node a to any lanelet arriving at b.
        best = None
        for (fa, fb), src in by_edge.items():
            if fa != str(a):
                continue
            for (ta, tb), dst in by_edge.items():
                if tb != str(b):
                    continue
                if src == dst:
                    sp = [src]
                else:
                    route = graph.getRoute(src, dst)
                    sp = list(route.shortestPath()) if route else None
                if sp:
                    length = sum(lanelet2.geometry.length2d(l) for l in sp)
                    if best is None or length < best[0]:
                        best = (length, [l.attributes["sdcs_to"] for l in sp])
        if best is None:
            ok = False
            print(f"  route {a}->{b}: NO lanelet route (quanser {q_len:.2f} m)")
        else:
            diff = abs(best[0] - q_len) / max(q_len, 1e-6)
            ok &= diff < 0.05
            print(f"  route {a}->{b}: lanelet {best[0]:.2f} m via nodes {best[1]}  "
                  f"quanser {q_len:.2f} m  ({diff * 100:.1f}% diff)")
    return ok and not errors and not dead_ends and not no_entry


def main():
    global MAT_SCALE
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--quanser", required=True, help="path to Quanser/libraries/python")
    ap.add_argument("--out", required=True, help="output .osm path")
    ap.add_argument("--scale", type=float, default=MAT_SCALE,
                    help=f"real mat / Quanser print (default {MAT_SCALE})")
    args = ap.parse_args()
    MAT_SCALE = args.scale

    roadmap, lmap = build(args.quanser)
    origin = Origin(ORIGIN_LAT, ORIGIN_LON)
    projector, proj_name = make_projector(origin)
    lanelet2.io.write(args.out, lmap, projector)

    yaml_path = os.path.splitext(args.out)[0] + ".yaml"
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(
            "# Lanelet2 map metadata — read by the LAD map server.\n"
            f"osm: {os.path.basename(args.out)}\n"
            f"projector: {proj_name}\n"
            f"origin: {{lat: {ORIGIN_LAT}, lon: {ORIGIN_LON}}}\n"
            "frame_id: map             # == odom == sim world: x = sim_x, y = -sim_z\n"
            "traffic: right_hand\n"
            f"lane_width: {round(LANE_WIDTH * MAT_SCALE, 4)}\n"
            "source: Quanser SDCSRoadMap (hal/products/mats.py), useSmallMap=False\n"
            f"scale: {MAT_SCALE}             # real mat / Quanser print (LAD mat: 6.080 / 6.130 m long sides)\n"
            f"floor: sdcs_cityscape.png (AVEDU config/sdcsMat.js, {FLOOR_M[0] * MAT_SCALE:.3f} x "
            f"{FLOOR_M[1] * MAT_SCALE:.3f} m, centred on origin)\n"
        )
    print(f"wrote {args.out} + {os.path.basename(yaml_path)} ({proj_name} projector)")

    if not validate(roadmap, args.out, projector):
        sys.exit("validation FAILED")
    print("validation OK")


if __name__ == "__main__":
    main()
