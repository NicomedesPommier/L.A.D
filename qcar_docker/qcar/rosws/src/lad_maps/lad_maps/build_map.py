#!/usr/bin/env python3
"""Write a Lanelet2 .osm from a LAD "lanelet build spec" and validate it.

The browser map editor (AVEDU .../sim/lanelet/laneletGen.js) computes all the
geometry; this script only turns it into Lanelet2 objects, writes them with
Lanelet2's own writer (so the file is guaranteed loadable) and checks routing.

stdin (JSON):
    { "out_dir": "/workspaces/<user>/<canvas>/maps", "name": "my_city",
      "spec": { points:[[id,x,y,z]], linestrings:[{id,pts,attrs}],
                lanelets:[{id,attrs,regs,left:[lsId,inv],right:[lsId,inv]}],
                regs:[{id,kind:'traffic_light'|'stop_sign',head,stop}],
                areas:[{id, outline, ring:[pointIds], attrs}], # type=multipolygon
                next:{laneletId:[expected successor ids]} },
      "project": {...} }          # optional: saved as <name>.ladmap.json
stdout (JSON report):
    { ok, errors, warnings, files, lanelets, regulatory_elements,
      routing_errors, dead_ends, unreachable, successor_mismatches }

Writes <name>.osm, <name>.yaml (projector + origin — load with map_io.load_map)
and, if given, <name>.ladmap.json.
"""
import json
import os
import re
import sys

import lanelet2
from lanelet2.core import (AttributeMap, Area, Lanelet, LaneletMap, LineString3d, Point3d,
                           TrafficLight, TrafficSign, TrafficSignsWithType)
from lanelet2.io import Origin

from lad_maps.map_io import load_map, make_projector

NAME_RE = re.compile(r'^[A-Za-z0-9_\-]{1,64}$')
ORIGIN = {'lat': 0.0, 'lon': 0.0}
PROJECTOR = 'local_cartesian'


def build(spec):
    pts = {int(p[0]): Point3d(int(p[0]), float(p[1]), float(p[2]), float(p[3] if len(p) > 3 else 0.0))
           for p in spec['points']}
    lss = {int(l['id']): LineString3d(int(l['id']), [pts[int(i)] for i in l['pts']],
                                      AttributeMap({k: str(v) for k, v in l['attrs'].items()}))
           for l in spec['linestrings']}
    regs = {}
    for r in spec.get('regs', []):
        head, stop = lss[int(r['head'])], lss[int(r['stop'])]
        if r['kind'] == 'traffic_light':
            regs[int(r['id'])] = TrafficLight(
                int(r['id']), AttributeMap({'type': 'regulatory_element', 'subtype': 'traffic_light'}),
                [head], stop)
        elif r['kind'] == 'stop_sign':
            regs[int(r['id'])] = TrafficSign(
                int(r['id']), AttributeMap({'type': 'regulatory_element', 'subtype': 'traffic_sign'}),
                TrafficSignsWithType([head], 'de206'), TrafficSignsWithType([], ''), [stop])
        else:
            raise ValueError(f"unknown regulatory element kind {r['kind']!r}")

    lmap = LaneletMap()
    for l in spec['lanelets']:
        def bound(ref):
            ls = lss[int(ref[0])]
            return ls.invert() if ref[1] else ls
        ll = Lanelet(int(l['id']), bound(l['left']), bound(l['right']),
                     AttributeMap({k: str(v) for k, v in l['attrs'].items()}))
        for rid in l.get('regs', []):
            ll.addRegulatoryElement(regs[int(rid)])
        lmap.add(ll)
    # Areas (parking, building, vegetation, …): one closed outer ring each.
    # The editor allocates the outline's id (`outline`) from the same counter
    # as everything else, so ids stay unique across the whole map.
    for a in spec.get('areas', []):
        ring = [pts[int(i)] for i in a['ring']]
        outline = LineString3d(int(a['outline']), ring + [ring[0]], AttributeMap({'type': 'area_outline'}))
        lmap.add(Area(int(a['id']), [outline], [], AttributeMap({k: str(v) for k, v in a['attrs'].items()})))
    return lmap


def validate(yaml_path, spec):
    loaded = load_map(yaml_path)
    graph, lmap, rules = loaded.graph, loaded.lmap, loaded.rules
    lanelets = list(lmap.laneletLayer)
    # Routing checks only make sense for lanelets a CAR may drive: walkways,
    # crosswalks, bicycle/bus lanes are not in the vehicle routing graph.
    drivable = {ll.id: ll for ll in lanelets if rules.canPass(ll)}
    following = {i: sorted(f.id for f in graph.following(ll)) for i, ll in drivable.items()}
    expected = {}
    for k, v in (spec.get('next') or {}).items():
        if int(k) in drivable:
            expected[int(k)] = sorted(int(x) for x in v if int(x) in drivable)
    mismatches = [{'lanelet': k, 'expected': v, 'got': following.get(k)}
                  for k, v in expected.items() if following.get(k) != v]
    return {
        'lanelets': len(lanelets),
        'drivable_lanelets': len(drivable),
        'areas': len(list(lmap.areaLayer)),
        'regulatory_elements': len(list(lmap.regulatoryElementLayer)),
        'routing_errors': [str(e) for e in loaded.errors][:20],
        'dead_ends': [i for i in drivable if not following[i]],
        'unreachable': [i for i, ll in drivable.items() if not graph.previous(ll)],
        'successor_mismatches': mismatches[:20],
    }


def main():
    req = json.load(sys.stdin)
    name, out_dir, spec = req['name'], req['out_dir'], req['spec']
    if not NAME_RE.match(name):
        raise ValueError('map name may only contain letters, digits, _ and -')
    os.makedirs(out_dir, exist_ok=True)
    osm = os.path.join(out_dir, f'{name}.osm')
    yaml_path = os.path.join(out_dir, f'{name}.yaml')

    lmap = build(spec)
    projector = make_projector(PROJECTOR, Origin(ORIGIN['lat'], ORIGIN['lon']))
    lanelet2.io.write(osm, lmap, projector)
    with open(yaml_path, 'w', encoding='utf-8') as f:
        f.write('# Lanelet2 map metadata — read by the LAD map server.\n'
                f'osm: {name}.osm\n'
                f'projector: {PROJECTOR}\n'
                f"origin: {{lat: {ORIGIN['lat']}, lon: {ORIGIN['lon']}}}\n"
                'frame_id: map             # == odom == sim world: x = sim_x, y = -sim_z\n'
                'traffic: right_hand\n'
                'source: LAD map editor (.ladmap.json)\n'
                'goal_tag: lad_to          # Go To node ids = editor junction ids\n')
    files = [osm, yaml_path]
    if req.get('project') is not None:
        proj_path = os.path.join(out_dir, f'{name}.ladmap.json')
        with open(proj_path, 'w', encoding='utf-8') as f:
            json.dump(req['project'], f)
        files.append(proj_path)

    report = validate(yaml_path, spec)
    errors = []
    if report['routing_errors']:
        errors.append('Lanelet2 routing graph reported errors')
    if report['successor_mismatches']:
        errors.append('Some lanes are not connected the way the editor drew them')
    warnings = []
    if report['dead_ends']:
        warnings.append(f"{len(report['dead_ends'])} lanelet(s) are dead ends")
    if report['unreachable']:
        warnings.append(f"{len(report['unreachable'])} lanelet(s) can't be reached from anywhere")
    print(json.dumps({'ok': not errors, 'errors': errors, 'warnings': warnings, 'files': files, **report}))


if __name__ == '__main__':
    try:
        main()
    except Exception as e:  # noqa: BLE001 — always answer with JSON
        print(json.dumps({'ok': False, 'errors': [f'{type(e).__name__}: {e}']}))
        sys.exit(1)
