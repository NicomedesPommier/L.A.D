"""Load a Lanelet2 map from its sidecar YAML (see docs/LANELET2_NAV2_INTEGRATION.md).

A map is a pair `<name>.osm` + `<name>.yaml`; the YAML records the projector
and origin the .osm was written with — loading with anything else shifts or
garbles the map, so always go through `load_map()`.
"""
import glob
import os
from dataclasses import dataclass

import yaml

import lanelet2
from lanelet2.io import Origin


@dataclass
class LoadedMap:
    lmap: object          # lanelet2.core.LaneletMap
    graph: object         # lanelet2.routing.RoutingGraph
    rules: object         # lanelet2 traffic rules (Germany / Vehicle)
    meta: dict            # parsed sidecar YAML
    osm_path: str
    errors: list          # RoutingGraph.checkValidity() messages


def make_projector(kind, origin):
    if kind == "local_cartesian" and hasattr(lanelet2.projection, "LocalCartesianProjector"):
        return lanelet2.projection.LocalCartesianProjector(origin)
    if kind in ("utm", "local_cartesian"):
        return lanelet2.projection.UtmProjector(origin)
    raise ValueError(f"unknown projector '{kind}' (expected local_cartesian or utm)")


def canvas_id_from_ns(sim_ns):
    """'/ws_efb84d34_8a75_…' → 'efb84d34-8a75-…' (the workspace namespace encodes the canvas id)."""
    ns = (sim_ns or '').strip('/')
    return ns[3:].replace('_', '-') if ns.startswith('ws_') else None


def resolve_map_yaml(path, canvas_id=None):
    """Find a map's sidecar YAML from what a student is likely to type.

    Accepts a full path, '/maps/<name>.yaml', '<name>.yaml' or just '<name>'.
    Search order: the path as given → this canvas's maps folder
    (/workspaces/*/<canvas_id>/maps/) → ./maps/ → the shared /maps library.
    Raises FileNotFoundError listing every place it looked.
    """
    p = (path or '').strip()
    if p and not p.endswith('.yaml'):
        p += '.yaml'
    if os.path.isfile(p):
        return p
    base = os.path.basename(p)
    candidates = []
    if canvas_id:
        candidates += sorted(glob.glob(f'/workspaces/*/{canvas_id}/maps/{base}'))
    candidates += [os.path.join(os.getcwd(), 'maps', base), os.path.join('/maps', base)]
    for c in candidates:
        if os.path.isfile(c):
            return c
    searched = [p] + ([f'/workspaces/*/{canvas_id}/maps/{base}'] if canvas_id else []) + candidates[-2:]
    raise FileNotFoundError(f"map '{path}' not found — looked in: " + ', '.join(dict.fromkeys(searched)))


def load_map(yaml_path):
    """Parse the sidecar YAML, load the .osm next to it and build the routing graph."""
    with open(yaml_path, "r", encoding="utf-8") as f:
        meta = yaml.safe_load(f) or {}
    osm = meta.get("osm") or os.path.splitext(os.path.basename(yaml_path))[0] + ".osm"
    osm_path = osm if os.path.isabs(osm) else os.path.join(os.path.dirname(yaml_path), osm)

    origin = meta.get("origin") or {}
    projector = make_projector(
        meta.get("projector", "local_cartesian"),
        Origin(float(origin.get("lat", 0.0)), float(origin.get("lon", 0.0))),
    )
    lmap = lanelet2.io.load(osm_path, projector)

    rules = lanelet2.traffic_rules.create(
        lanelet2.traffic_rules.Locations.Germany,
        lanelet2.traffic_rules.Participants.Vehicle,
    )
    graph = lanelet2.routing.RoutingGraph(lmap, rules)
    return LoadedMap(lmap=lmap, graph=graph, rules=rules, meta=meta, osm_path=osm_path,
                     errors=list(graph.checkValidity()))
