// =============================================================================
// FILE: src/components/sim/lanelet/LaneletEditor.jsx
// Lanelet2 map editor ("Map Creator"). Students draw ROADS between JUNCTIONS;
// laneletGen.js turns that into real Lanelet2 lanes + junction connectors, live.
// Save & Build writes <canvas>/maps/<name>.{ladmap.json,osm,yaml} through the
// lad_maps builder, which validates routing with Lanelet2 itself.
//
// Tools: Select (drag junctions/bends, Delete removes) · Road (click start,
// click bends, click a junction or another road to finish; Enter = finish at
// the last bend) · Traffic light / Stop sign (click a lane end at a junction) ·
// Pedestrian (click a path, Enter) · Obstacle · NPC car · Spawn.
// View: wheel = zoom, right-drag = pan. Ctrl+Z = undo.
// =============================================================================
import React, { Suspense, useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { Canvas, useLoader } from '@react-three/fiber';
import { Html, Line, OrbitControls } from '@react-three/drei';
import * as THREE from 'three';

import {
  emptyProject, normalizeProject, makeJunction, nextJunctionName, makeRoad, makePedestrian,
  makeObstacle, makeNpcCar, uid, OBSTACLE_KINDS, DEFAULT_LIGHT_TIMING, DEFAULT_LANE_WIDTH,
  DEFAULT_MIN_TURN_RADIUS, makeCrosswalk, makeWalkway, makeArea, nextParkingName, stallPoints,
  ROAD_SUBTYPES, PARTICIPANTS, AREA_SUBTYPES,
} from './laneletModel';
import { generateLanelets, nearestLanePose, roadCenterline, projectOnPolyline } from './laneletGen';
import LaneletRoadsView from './LaneletRoadsView';
import { CarModel, ObstacleModel } from './MapActors';
import { FLOOR_PRESETS, resolveFloor } from './floors';
import fileApi, { buildLaneletMap, listLaneletMaps } from '../../../services/fileApi';

const SNAP = 0.3;          // m — click within this of a junction/road to attach
const GRID = 0.05;         // m — position rounding
const H = 0.03;            // m — handle height above the road

const TOOLS = [
  { id: 'select', icon: '⤢', label: 'Select', hint: 'Click to select · drag junctions/bends · Delete removes' },
  { id: 'road', icon: '🛣', label: 'Road', hint: 'Click start, click bends, click a junction/road to finish · Enter ends at the last bend · Esc cancels' },
  { id: 'light', icon: '🚦', label: 'Light', hint: 'Click a lane end (cyan ring) at a junction to add/remove a traffic light' },
  { id: 'stop', icon: '🛑', label: 'Stop', hint: 'Click a lane end (cyan ring) to add/remove a stop sign + stop line' },
  { id: 'cross', icon: '🦓', label: 'Crosswalk', hint: 'Click a road to add a crosswalk (Lanelet2 subtype=crosswalk)' },
  { id: 'walkway', icon: '🛤', label: 'Walkway', hint: 'Click a sidewalk path · Enter to finish (subtype=walkway)' },
  { id: 'stall', icon: '🅿', label: 'Stall', hint: 'Click beside a road to add a parking stall (named P1, P2…)' },
  { id: 'area', icon: '⬠', label: 'Area', hint: 'Click a polygon · Enter to finish — pick the kind in the panel (parking, building, …)' },
  { id: 'ped', icon: '🚶', label: 'Walker', hint: 'Click the walking path (e.g. across a road) · Enter to finish' },
  { id: 'obs', icon: '📦', label: 'Obstacle', hint: 'Click to place the obstacle chosen in the panel' },
  { id: 'npc', icon: '🚙', label: 'NPC car', hint: 'Click a lane to place a car that drives on its own' },
  { id: 'spawn', icon: '🚗', label: 'Spawn', hint: 'Click a lane — the QCar starts there, facing along it' },
];

const snap = (v) => Math.round(v / GRID) * GRID;
/** Point-in-polygon (ray casting); poly = [[x, y], …]. */
const insidePoly = (pt, poly) => {
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const [xi, yi] = poly[i], [xj, yj] = poly[j];
    if ((yi > pt.y) !== (yj > pt.y) && pt.x < ((xj - xi) * (pt.y - yi)) / (yj - yi) + xi) inside = !inside;
  }
  return inside;
};
const polylineDist = (pt, path) => projectOnPolyline(path.map((q) => [q.x, q.y]), pt.x, pt.y)?.d ?? Infinity;
const toMap = (p) => ({ x: snap(p.x), y: snap(-p.z) });
const dist = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);

// ── Small scene pieces ───────────────────────────────────────────────────────
function FloorBackdrop({ floor }) {
  const f = resolveFloor(floor);
  if (!f) return null;
  return (
    <Suspense fallback={null}>
      <FloorMesh url={f.url} width={f.width} height={f.height} />
    </Suspense>
  );
}
function FloorMesh({ url, width, height }) {
  const tex = useLoader(THREE.TextureLoader, url);
  return (
    <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.001, 0]}>
      <planeGeometry args={[width, height]} />
      <meshBasicMaterial map={tex} />
    </mesh>
  );
}

function Handle({ x, y, color, r = 0.06, label, onDown, active }) {
  return (
    <group position={[x, H, -y]}>
      <mesh onPointerDown={onDown}>
        <sphereGeometry args={[active ? r * 1.35 : r, 16, 12]} />
        <meshBasicMaterial color={color} />
      </mesh>
      {label && (
        <Html center position={[0, 0.12, 0]} style={{ pointerEvents: 'none' }}>
          <div style={S.tag}>{label}</div>
        </Html>
      )}
    </group>
  );
}

const flat = (pts, h = H) => pts.map((p) => [p.x ?? p[0], h, -(p.y ?? p[1])]);

// ── Editor ───────────────────────────────────────────────────────────────────
export default function LaneletEditor({ canvasId }) {
  const [project, setProject] = useState(emptyProject);
  const [name, setName] = useState('my_city');
  const [tool, setTool] = useState('road');
  const [sel, setSel] = useState(null);            // { type, id }
  const [draft, setDraft] = useState(null);        // road: { start, via, created } · ped: { path }
  const [hover, setHover] = useState(null);        // map {x, y} under the cursor
  const [notice, setNotice] = useState(null);      // why the last click did nothing
  const [obsKind, setObsKind] = useState('cone');
  const [areaKind, setAreaKind] = useState('parking');
  const [maps, setMaps] = useState({ shared: [], canvas: [] });
  const [report, setReport] = useState(null);
  const [busy, setBusy] = useState(false);
  const history = useRef([]);
  const drag = useRef(null);                       // { kind:'junction'|'via', id, index }
  const controls = useRef(null);

  const gen = useMemo(() => {
    try { return generateLanelets(project); }
    catch (e) { return { errors: [`Generator crashed: ${e.message}`], warnings: [], render: null, graph: { lanelets: [] }, spec: null }; }
  }, [project]);

  // All edits go through update() so Ctrl+Z works. It runs fn SYNCHRONOUSLY on
  // the latest project (ref), not inside a React state updater: callers read
  // values fn computes (e.g. a new junction id) right after the call, and
  // updaters may run later — or twice under StrictMode.
  const projectRef = useRef(project);
  projectRef.current = project;
  const update = useCallback((fn) => {
    const prev = projectRef.current;
    const next = fn(prev);
    if (next === prev) return;
    history.current = [...history.current.slice(-49), prev];
    projectRef.current = next;
    setProject(next);
    setReport(null);
  }, []);
  const undo = useCallback(() => {
    const prev = history.current.pop();
    if (prev) { projectRef.current = prev; setProject(prev); setSel(null); setDraft(null); }
  }, []);

  const refreshMaps = useCallback(() => {
    if (canvasId) listLaneletMaps(canvasId).then(setMaps).catch(() => {});
  }, [canvasId]);
  useEffect(refreshMaps, [refreshMaps]);

  // ── Picking helpers ─────────────────────────────────────────────────────────
  const junctionAt = (p, pt, exclude) => p.junctions
    .filter((j) => j.id !== exclude)
    .map((j) => ({ j, d: dist(j, pt) })).filter((c) => c.d < SNAP)
    .sort((a, b) => a.d - b.d)[0]?.j || null;

  const roadAt = (p, pt) => {
    let best = null;
    for (const r of p.roads) {
      const hit = projectOnPolyline(roadCenterline(p, r), pt.x, pt.y);
      if (hit && hit.d < SNAP && (!best || hit.d < best.hit.d)) best = { road: r, hit };
    }
    return best;
  };

  // Lane ends at junctions — where lights / stop signs attach.
  const approaches = useMemo(() => gen.graph.lanelets
    .filter((l) => l.kind === 'lane' && l.lane === 0)
    .map((l) => ({ road: l.road, end: l.dir === 'ab' ? 'b' : 'a', x: l.centerline.at(-1)[0], y: l.centerline.at(-1)[1] })),
  [gen]);

  /** Split `road` at the projected point → new junction; returns [project, junctionId]. */
  const splitRoad = (p, road, hit) => {
    const line = roadCenterline(p, road);
    const viaS = (road.via || []).map((v) => projectOnPolyline(line, v.x, v.y).s);
    const J = makeJunction(snap(hit.x), snap(hit.y), nextJunctionName(p));
    const r1 = { ...road, id: uid('road'), b: J.id, via: road.via.filter((_, i) => viaS[i] < hit.s) };
    const r2 = { ...road, id: uid('road'), a: J.id, via: road.via.filter((_, i) => viaS[i] >= hit.s) };
    const remap = (item) => (item.road !== road.id ? item : { ...item, road: item.end === 'a' ? r1.id : r2.id });
    return [{
      ...p,
      junctions: [...p.junctions, J],
      roads: [...p.roads.filter((r) => r.id !== road.id), r1, r2],
      lights: p.lights.map(remap), stopSigns: p.stopSigns.map(remap),
    }, J.id];
  };

  /** Junction for a road endpoint click: existing, split a road, or new. */
  const attachPoint = (p, pt, exclude) => {
    const j = junctionAt(p, pt, exclude);
    if (j) return [p, j.id, false];
    const hit = roadAt(p, pt);
    if (hit) { const [np, jid] = splitRoad(p, hit.road, hit.hit); return [np, jid, true]; }
    const J = makeJunction(pt.x, pt.y, nextJunctionName(p));
    return [{ ...p, junctions: [...p.junctions, J] }, J.id, true];
  };

  // ── Tool actions ────────────────────────────────────────────────────────────
  const finishRoad = (endPt) => {
    if (!draft || draft.kind !== 'road') return;
    update((p) => {
      let np = p, endId;
      if (endPt) [np, endId] = attachPoint(p, endPt, null);
      else {
        // Enter: the last bend becomes the end junction.
        const last = draft.via.at(-1);
        if (!last) return p;
        const J = makeJunction(last.x, last.y, nextJunctionName(p));
        np = { ...p, junctions: [...p.junctions, J] };
        endId = J.id;
      }
      const via = endPt ? draft.via : draft.via.slice(0, -1);
      if (endId === draft.start && via.length < 2) return p;
      const road = makeRoad(draft.start, endId, via);
      setSel({ type: 'road', id: road.id });
      return { ...np, roads: [...np.roads, road] };
    });
    setDraft(null);
  };

  const cancelDraft = () => {
    if (draft?.kind === 'road' && draft.created) {
      // Drop the start junction we created if nothing uses it.
      update((p) => (p.roads.some((r) => r.a === draft.start || r.b === draft.start)
        ? p : { ...p, junctions: p.junctions.filter((j) => j.id !== draft.start) }));
    }
    setDraft(null);
  };

  const onGroundClick = (e) => {
    setNotice(null);
    if (e.delta > 4 || e.button !== 0) return;
    const pt = toMap(e.point);
    if (tool === 'select') {
      const cur = projectRef.current;
      const cw = (gen.render?.crosswalks || []).find((c) => c.bars.some((b) => insidePoly(pt, b)));
      if (cw) { setSel({ type: 'cross', id: cw.id }); return; }
      const wk = cur.walkways.find((w) => polylineDist(pt, w.path) < (w.width || 0.25) / 2 + 0.03);
      if (wk) { setSel({ type: 'walkway', id: wk.id }); return; }
      const r = roadAt(cur, pt);
      if (r) { setSel({ type: 'road', id: r.road.id }); return; }
      // Areas last: they're big and often sit under roads / stalls.
      const ar = [...cur.areas].reverse().find((a) => insidePoly(pt, a.points.map((q) => [q.x, q.y])));
      setSel(ar ? { type: 'area', id: ar.id } : null);
      return;
    }
    if (tool === 'road') {
      if (!draft) {
        let startId, created;
        update((p) => { const [np, jid, c] = attachPoint(p, pt, null); startId = jid; created = c; return np; });
        setDraft({ kind: 'road', start: startId, via: [], created });
        return;
      }
      const cur = projectRef.current;
      const j = junctionAt(cur, pt, draft.via.length >= 2 ? null : draft.start);
      if (j || roadAt(cur, pt)) { finishRoad(pt); return; }
      setDraft({ ...draft, via: [...draft.via, pt] });
      return;
    }
    if (tool === 'light' || tool === 'stop') {
      const a = approaches.map((c) => ({ c, d: dist(c, pt) })).filter((c) => c.d < 0.5).sort((x, y) => x.d - y.d)[0]?.c;
      if (!a) return;
      const key = tool === 'light' ? 'lights' : 'stopSigns';
      update((p) => {
        const has = p[key].find((x) => x.road === a.road && x.end === a.end);
        return { ...p, [key]: has ? p[key].filter((x) => x !== has) : [...p[key], { id: uid(tool), road: a.road, end: a.end }] };
      });
      return;
    }
    if (tool === 'ped') {
      setDraft((d) => ({ kind: 'ped', path: [...(d?.kind === 'ped' ? d.path : []), pt] }));
      return;
    }
    if (tool === 'walkway' || tool === 'area') {
      setDraft((d) => ({ kind: tool, path: [...(d?.kind === tool ? d.path : []), pt] }));
      return;
    }
    if (tool === 'cross') {
      const cur = projectRef.current;
      const hit = roadAt(cur, pt);
      if (!hit) return;
      const line = roadCenterline(cur, hit.road);
      const total = projectOnPolyline(line, line.at(-1)[0], line.at(-1)[1]).s || 1;
      const cw = makeCrosswalk(hit.road.id, +(hit.hit.s / total).toFixed(3));
      update((p) => ({ ...p, crosswalks: [...p.crosswalks, cw] }));
      setSel({ type: 'cross', id: cw.id });
      return;
    }
    if (tool === 'stall') {
      // Stall beside the nearest lane, on the side that was clicked, entry facing the road.
      const lane = nearestLanePose(gen.graph, pt.x, pt.y);
      if (!lane || lane.d > 0.8) return;
      const fx = Math.cos(lane.yaw), fy = Math.sin(lane.yaw);
      const side = Math.sign((pt.y - lane.y) * fx - (pt.x - lane.x) * fy) || 1;   // +1 = left of the lane
      const nx = -fy * side, ny = fx * side;
      const off = DEFAULT_LANE_WIDTH / 2 + 0.03;
      const yaw = Math.atan2(ny, nx);
      const ar = makeArea('parking', stallPoints(lane.x + nx * off, lane.y + ny * off, yaw), {
        name: nextParkingName(projectRef.current), stall: { yaw: +yaw.toFixed(4), kind: 'perpendicular' },
      });
      update((p) => ({ ...p, areas: [...p.areas, ar] }));
      setSel({ type: 'area', id: ar.id });
      return;
    }
    if (tool === 'obs') {
      const lane = nearestLanePose(gen.graph, pt.x, pt.y);
      const o = makeObstacle(obsKind, pt.x, pt.y, lane && lane.d < 0.4 ? lane.yaw : 0);
      update((p) => ({ ...p, obstacles: [...p.obstacles, o] }));
      setSel({ type: 'obs', id: o.id });
      return;
    }
    if (tool === 'npc' || tool === 'spawn') {
      const lane = nearestLanePose(gen.graph, pt.x, pt.y);
      if (!lane || lane.d > 0.5) {
        setNotice(lane
          ? `No lane here — click within 0.5 m of a lane (nearest is ${lane.d.toFixed(2)} m away)`
          : 'This map has no lanes yet — draw roads first (🛣 Road), then place the car on one');
        return;
      }
      if (tool === 'spawn') {
        update((p) => ({ ...p, spawn: { x: +lane.x.toFixed(3), y: +lane.y.toFixed(3), yaw: +lane.yaw.toFixed(4) } }));
      } else {
        const n = makeNpcCar(+lane.x.toFixed(3), +lane.y.toFixed(3));
        update((p) => ({ ...p, npcCars: [...p.npcCars, n] }));
        setSel({ type: 'npc', id: n.id });
      }
    }
  };

  const onGroundMove = (e) => {
    const pt = toMap(e.point);
    setHover(pt);
    const d = drag.current;
    if (!d) return;
    setProject((p) => {
      if (d.kind === 'junction') return { ...p, junctions: p.junctions.map((j) => (j.id === d.id ? { ...j, ...pt } : j)) };
      if (d.kind === 'via') return { ...p, roads: p.roads.map((r) => (r.id !== d.id ? r : { ...r, via: r.via.map((v, i) => (i === d.index ? pt : v)) })) };
      if (d.kind === 'obs') return { ...p, obstacles: p.obstacles.map((o) => (o.id === d.id ? { ...o, ...pt } : o)) };
      return p;
    });
  };

  const startDrag = (kind, id, index) => (e) => {
    if (tool !== 'select' || e.button !== 0) return;
    e.stopPropagation();
    history.current = [...history.current.slice(-49), projectRef.current];   // one undo step per drag
    drag.current = { kind, id, index };
    setSel({ type: kind === 'via' ? 'road' : kind, id });
  };
  useEffect(() => {
    const up = () => { drag.current = null; };
    window.addEventListener('pointerup', up);
    return () => window.removeEventListener('pointerup', up);
  }, []);

  const deleteSelected = useCallback(() => {
    if (!sel) return;
    update((p) => {
      const { type, id } = sel;
      if (type === 'junction') {
        const gone = new Set(p.roads.filter((r) => r.a === id || r.b === id).map((r) => r.id));
        const keep = (x) => !gone.has(x.road);
        return { ...p, junctions: p.junctions.filter((j) => j.id !== id), roads: p.roads.filter((r) => !gone.has(r.id)),
          lights: p.lights.filter(keep), stopSigns: p.stopSigns.filter(keep) };
      }
      if (type === 'road') {
        const keep = (x) => x.road !== id;
        return { ...p, roads: p.roads.filter((r) => r.id !== id), lights: p.lights.filter(keep),
          stopSigns: p.stopSigns.filter(keep), crosswalks: p.crosswalks.filter(keep) };
      }
      const key = { ped: 'pedestrians', obs: 'obstacles', npc: 'npcCars', cross: 'crosswalks', walkway: 'walkways', area: 'areas' }[type];
      return key ? { ...p, [key]: p[key].filter((x) => x.id !== id) } : p;
    });
    setSel(null);
  }, [sel, update]);

  // ── Keyboard ────────────────────────────────────────────────────────────────
  useEffect(() => {
    const onKey = (e) => {
      if (/INPUT|SELECT|TEXTAREA/.test(document.activeElement?.tagName)) return;
      if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z') { e.preventDefault(); undo(); return; }
      if (e.key === 'Escape') { cancelDraft(); setSel(null); }
      if (e.key === 'Enter') {
        if (draft?.kind === 'road') finishRoad(null);
        if (draft?.kind === 'walkway' && draft.path.length >= 2) {
          const wk = makeWalkway(draft.path);
          update((p) => ({ ...p, walkways: [...p.walkways, wk] }));
          setSel({ type: 'walkway', id: wk.id });
          setDraft(null);
        }
        if (draft?.kind === 'area' && draft.path.length >= 3) {
          const ar = makeArea(areaKind, draft.path, areaKind === 'parking' ? { name: nextParkingName(projectRef.current) } : {});
          update((p) => ({ ...p, areas: [...p.areas, ar] }));
          setSel({ type: 'area', id: ar.id });
          setDraft(null);
        }
        if (draft?.kind === 'ped' && draft.path.length >= 2) {
          const ped = makePedestrian(draft.path);
          update((p) => ({ ...p, pedestrians: [...p.pedestrians, ped] }));
          setSel({ type: 'ped', id: ped.id });
          setDraft(null);
        }
      }
      if ((e.key === 'Delete' || e.key === 'Backspace') && sel) { e.preventDefault(); deleteSelected(); }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  });

  // ── Save / load ─────────────────────────────────────────────────────────────
  const save = async () => {
    if (!canvasId) { alert('No IDE workspace detected.'); return; }
    if (gen.errors.length) { setReport({ ok: false, errors: gen.errors, warnings: gen.warnings }); return; }
    if (!/^[A-Za-z0-9_-]{1,64}$/.test(name)) { alert('Map name: letters, digits, _ and - only'); return; }
    setBusy(true);
    try {
      const next = Object.fromEntries(gen.graph.lanelets.map((l) => [l.id, l.next]));
      const res = await buildLaneletMap(canvasId, { name, spec: { ...gen.spec, next }, project });
      setReport(res);
      refreshMaps();
    } catch (e) {
      setReport({ ok: false, errors: [e.message] });
    } finally {
      setBusy(false);
    }
  };

  const load = async (path) => {
    if (!path) return;
    try {
      const file = await fileApi.readFromDocker(canvasId, path);
      history.current = [];
      setProject(normalizeProject(JSON.parse(file.content)));
      setName(path.split('/').pop().replace('.ladmap.json', ''));
      setSel(null); setDraft(null); setReport(null);
    } catch (e) { alert('Load failed: ' + e.message); }
  };

  // ── Selection panel ─────────────────────────────────────────────────────────
  const selected = sel && {
    junction: () => project.junctions.find((j) => j.id === sel.id),
    road: () => project.roads.find((r) => r.id === sel.id),
    ped: () => project.pedestrians.find((x) => x.id === sel.id),
    obs: () => project.obstacles.find((x) => x.id === sel.id),
    npc: () => project.npcCars.find((x) => x.id === sel.id),
    cross: () => project.crosswalks.find((x) => x.id === sel.id),
    walkway: () => project.walkways.find((x) => x.id === sel.id),
    area: () => project.areas.find((x) => x.id === sel.id),
  }[sel.type]?.();
  const patch = (key, id, changes) => update((p) => ({ ...p, [key]: p[key].map((x) => (x.id === id ? { ...x, ...changes } : x)) }));
  const numIn = (value, onChange, opts = {}) => (
    <input type="number" style={S.num} value={value ?? ''} step={opts.step ?? 0.05} min={opts.min} max={opts.max}
      placeholder={opts.placeholder} onChange={(e) => onChange(e.target.value === '' ? null : +e.target.value)} />
  );

  let panel = null;
  if (sel?.type === 'road' && selected) {
    const r = selected;
    panel = (
      <>
        <div style={S.cardTitle}>Road</div>
        <div style={S.row}><label style={S.lbl}>Lanes →</label>{numIn(r.lanesAB, (v) => patch('roads', r.id, { lanesAB: Math.max(0, Math.min(3, v | 0)) }), { step: 1, min: 0, max: 3 })}</div>
        <div style={S.row}><label style={S.lbl}>Lanes ←</label>{numIn(r.lanesBA, (v) => patch('roads', r.id, { lanesBA: Math.max(0, Math.min(3, v | 0)) }), { step: 1, min: 0, max: 3 })}</div>
        <div style={S.row}><label style={S.lbl}>Lane width (m)</label>{numIn(r.laneWidth, (v) => patch('roads', r.id, { laneWidth: v || DEFAULT_LANE_WIDTH }), { step: 0.01, min: 0.15 })}</div>
        <div style={S.row}><label style={S.lbl}>Speed limit (m/s)</label>{numIn(r.speedLimit, (v) => patch('roads', r.id, { speedLimit: v }), { step: 0.05, min: 0, placeholder: 'none' })}</div>
        <div style={S.row}><label style={S.lbl}>Type</label>
          <select style={S.num} value={r.subtype || 'road'} onChange={(e) => patch('roads', r.id, { subtype: e.target.value })}>
            {ROAD_SUBTYPES.map((t) => <option key={t.value} value={t.value}>{t.label}</option>)}
          </select></div>
        <div style={S.hint}>{ROAD_SUBTYPES.find((t) => t.value === (r.subtype || 'road'))?.hint}
          {ROAD_SUBTYPES.find((t) => t.value === (r.subtype || 'road'))?.cars === false && ' — cars (and NPCs) will not use it.'}</div>
        <div style={S.row}><label style={S.lbl}>Location</label>
          <select style={S.num} value={r.location || 'urban'} onChange={(e) => patch('roads', r.id, { location: e.target.value })}>
            <option value="urban">urban</option><option value="nonurban">nonurban</option>
          </select></div>
        <div style={S.row}><label style={S.lbl}>Name</label>
          <input style={S.num} value={r.name || ''} placeholder="road_name" onChange={(e) => patch('roads', r.id, { name: e.target.value })} /></div>
        <details style={{ margin: '4px 0' }}>
          <summary style={{ ...S.lbl, cursor: 'pointer' }}>Who may use it (override)</summary>
          {PARTICIPANTS.map((pp) => (
            <label key={pp} style={{ display: 'flex', alignItems: 'center', gap: 4, fontSize: 11 }}>
              <input type="checkbox" checked={(r.participants || []).includes(pp)}
                onChange={(e) => patch('roads', r.id, { participants: e.target.checked
                  ? [...(r.participants || []), pp] : (r.participants || []).filter((x) => x !== pp) })} /> {pp}
            </label>
          ))}
          <div style={S.hint}>None ticked = Lanelet2 infers it from the type. Ticking any = ONLY those may use it.</div>
        </details>
        <div style={S.hint}>{r.via.length} bend point(s) · drag the orange dots in Select mode</div>
        {r.via.length > 0 && <button style={S.btn} onClick={() => patch('roads', r.id, { via: [] })}>Straighten (remove bends)</button>}
      </>
    );
  } else if (sel?.type === 'junction' && selected) {
    const j = selected;
    const t = { ...DEFAULT_LIGHT_TIMING, ...(project.lightTiming[j.id] || {}) };
    const hasLights = project.lights.some((l) => project.roads.find((r) => r.id === l.road)?.[l.end] === j.id);
    const setT = (k) => (v) => update((p) => ({ ...p, lightTiming: { ...p.lightTiming, [j.id]: { ...t, [k]: v ?? DEFAULT_LIGHT_TIMING[k] } } }));
    panel = (
      <>
        <div style={S.cardTitle}>Junction {j.name}</div>
        <div style={S.row}><label style={S.lbl}>Name (Go To target)</label>
          <input style={S.num} value={j.name || ''} onChange={(e) => patch('junctions', j.id, { name: e.target.value.replace(/[^A-Za-z0-9_-]/g, '') })} /></div>
        <div style={S.row}><label style={S.lbl}>Radius (m)</label>{numIn(j.radius, (v) => patch('junctions', j.id, { radius: v }), { placeholder: 'auto' })}</div>
        {hasLights && (
          <>
            <div style={{ ...S.cardTitle, marginTop: 8 }}>Light timing (s)</div>
            <div style={S.row}><label style={S.lbl}>Green</label>{numIn(t.green, setT('green'), { step: 0.5, min: 0.5 })}</div>
            <div style={S.row}><label style={S.lbl}>Yellow</label>{numIn(t.yellow, setT('yellow'), { step: 0.5, min: 0 })}</div>
            <div style={S.row}><label style={S.lbl}>All red</label>{numIn(t.allRed, setT('allRed'), { step: 0.5, min: 0 })}</div>
          </>
        )}
      </>
    );
  } else if (sel?.type === 'ped' && selected) {
    const w = selected;
    panel = (
      <>
        <div style={S.cardTitle}>Pedestrian</div>
        <div style={S.row}><label style={S.lbl}>Mode</label>
          <select style={S.num} value={w.mode} onChange={(e) => patch('pedestrians', w.id, { mode: e.target.value })}>
            <option value="loop">Loop (walk back and forth)</option>
            <option value="trigger">Trigger (cross when the car is near)</option>
          </select></div>
        <div style={S.row}><label style={S.lbl}>Speed (m/s)</label>{numIn(w.speed, (v) => patch('pedestrians', w.id, { speed: v ?? 0.12 }), { step: 0.02, min: 0.02 })}</div>
        {w.mode === 'loop'
          ? <div style={S.row}><label style={S.lbl}>Pause at ends (s)</label>{numIn(w.pause, (v) => patch('pedestrians', w.id, { pause: v ?? 0 }), { step: 0.5, min: 0 })}</div>
          : <div style={S.row}><label style={S.lbl}>Trigger distance (m)</label>{numIn(w.triggerDistance, (v) => patch('pedestrians', w.id, { triggerDistance: v ?? 1 }), { step: 0.1, min: 0.2 })}</div>}
      </>
    );
  } else if (sel?.type === 'obs' && selected) {
    const o = selected;
    panel = (
      <>
        <div style={S.cardTitle}>Obstacle</div>
        <div style={S.row}><label style={S.lbl}>Kind</label>
          <select style={S.num} value={o.kind} onChange={(e) => patch('obstacles', o.id, { kind: e.target.value })}>
            {OBSTACLE_KINDS.map((k) => <option key={k} value={k}>{k}</option>)}
          </select></div>
        <div style={S.row}><label style={S.lbl}>Heading (°)</label>
          {numIn(Math.round((o.yaw || 0) * 180 / Math.PI), (v) => patch('obstacles', o.id, { yaw: ((v || 0) * Math.PI) / 180 }), { step: 15 })}</div>
        <div style={S.hint}>Drag it in Select mode to move.</div>
      </>
    );
  } else if (sel?.type === 'cross' && selected) {
    panel = (
      <>
        <div style={S.cardTitle}>Crosswalk</div>
        <div style={S.row}><label style={S.lbl}>Width (m)</label>{numIn(selected.width, (v) => patch('crosswalks', selected.id, { width: v ?? 0.3 }), { step: 0.05, min: 0.15 })}</div>
        <div style={S.row}><label style={S.lbl}>Position (0–1)</label>{numIn(selected.t, (v) => patch('crosswalks', selected.id, { t: Math.min(0.92, Math.max(0.08, v ?? 0.5)) }), { step: 0.05, min: 0, max: 1 })}</div>
        <div style={S.hint}>Lanelet2 subtype=crosswalk (pedestrians, both directions). Draw a 🚶 walker across it.</div>
      </>
    );
  } else if (sel?.type === 'walkway' && selected) {
    panel = (
      <>
        <div style={S.cardTitle}>Walkway</div>
        <div style={S.row}><label style={S.lbl}>Width (m)</label>{numIn(selected.width, (v) => patch('walkways', selected.id, { width: v ?? 0.25 }), { step: 0.05, min: 0.1 })}</div>
        <div style={S.hint}>Lanelet2 subtype=walkway — pedestrians only, not in the car routing graph.</div>
      </>
    );
  } else if (sel?.type === 'area' && selected) {
    const a = selected;
    panel = (
      <>
        <div style={S.cardTitle}>{a.stall ? 'Parking stall' : 'Area'}</div>
        <div style={S.row}><label style={S.lbl}>Kind</label>
          <select style={S.num} value={a.subtype} onChange={(e) => patch('areas', a.id, { subtype: e.target.value })}>
            {AREA_SUBTYPES.map((t) => <option key={t.value} value={t.value}>{t.label}</option>)}
          </select></div>
        <div style={S.hint}>{AREA_SUBTYPES.find((t) => t.value === a.subtype)?.hint}
          {' · '}{AREA_SUBTYPES.find((t) => t.value === a.subtype)?.drivable ? 'drivable for Nav2' : 'blocked for Nav2'}</div>
        {a.subtype === 'parking' && (
          <div style={S.row}><label style={S.lbl}>Name (Go To target)</label>
            <input style={S.num} value={a.name || ''} onChange={(e) => patch('areas', a.id, { name: e.target.value.replace(/[^A-Za-z0-9_-]/g, '') })} /></div>
        )}
        {a.stall && <div style={S.hint}>Go To “{a.name}” drives to the lane beside the stall entry.</div>}
      </>
    );
  } else if (sel?.type === 'npc' && selected) {
    panel = (
      <>
        <div style={S.cardTitle}>NPC car</div>
        <div style={S.row}><label style={S.lbl}>Cruise speed (m/s)</label>{numIn(selected.speed, (v) => patch('npcCars', selected.id, { speed: v ?? 0.3 }), { step: 0.05, min: 0.05 })}</div>
        <div style={S.hint}>Drives the lanes, picks a random turn at each junction, stops at red lights, stop signs and behind other cars.</div>
      </>
    );
  }

  // ── Render ──────────────────────────────────────────────────────────────────
  const selRoad = sel?.type === 'road' ? project.roads.find((r) => r.id === sel.id) : null;
  const draftLine = draft?.kind === 'road'
    ? [project.junctions.find((j) => j.id === draft.start), ...draft.via, hover].filter(Boolean)
    : ['ped', 'walkway'].includes(draft?.kind) ? [...draft.path, hover].filter(Boolean)
    : draft?.kind === 'area' ? [...draft.path, hover, draft.path[0]].filter(Boolean) : null;
  const toolInfo = TOOLS.find((t) => t.id === tool);
  const counts = `${project.junctions.length} junctions · ${project.roads.length} roads · `
    + `${gen.graph.lanelets.length} lanelets · ${project.lights.length} lights · ${project.stopSigns.length} stops · `
    + `${project.pedestrians.length} walkers · ${project.obstacles.length} obstacles · ${project.npcCars.length} NPCs`;

  return (
    <div style={S.root}>
      {/* Top bar */}
      <div style={S.bar}>
        <span style={{ color: '#7ad4ff', fontWeight: 700 }}>🗺 Lanelet2 Map Creator</span>
        <input style={{ ...S.num, width: 140 }} value={name} onChange={(e) => setName(e.target.value)} title="Map name" />
        <button style={S.btnP} onClick={save} disabled={busy}>{busy ? 'Building…' : '💾 Save & Build'}</button>
        <select style={S.sel} value="" onChange={(e) => load(e.target.value)}>
          <option value="">— load map —</option>
          {maps.canvas.filter((m) => m.project).map((m) => <option key={m.name} value={m.project}>{m.name}</option>)}
        </select>
        <button style={S.btn} onClick={() => { if (window.confirm('Start a new empty map?')) { history.current = []; setProject(emptyProject()); setSel(null); setDraft(null); setReport(null); } }}>＋ New</button>
        <button style={S.btn} onClick={undo} title="Ctrl+Z">↶ Undo</button>
        <div style={{ flex: 1 }} />
        <span style={S.hint}>{counts}</span>
      </div>

      <div style={S.body}>
        {/* Tool bar */}
        <div style={S.tools}>
          {TOOLS.map((t) => (
            <button key={t.id} title={`${t.label} — ${t.hint}`}
              style={{ ...S.toolBtn, ...(tool === t.id ? S.toolActive : {}) }}
              onClick={() => { cancelDraft(); setTool(t.id); }}>
              <div style={{ fontSize: 18 }}>{t.icon}</div><div style={{ fontSize: 9 }}>{t.label}</div>
            </button>
          ))}
        </div>

        {/* Canvas */}
        <div style={{ flex: 1, position: 'relative', minWidth: 0 }}>
          <Canvas camera={{ position: [0, 9, 0.001], fov: 45 }} onContextMenu={(e) => e.preventDefault()}
            style={{ position: 'absolute', inset: 0, background: '#0b1622' }}>
            <ambientLight intensity={1.2} />
            <directionalLight position={[5, 10, 5]} intensity={1.2} />
            <gridHelper args={[40, 80, '#1c3a52', '#12263a']} position={[0, 0, 0]} />
            <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, 0.002, 0]}
              onClick={onGroundClick} onPointerMove={onGroundMove}>
              <planeGeometry args={[200, 200]} />
              <meshBasicMaterial transparent opacity={0} depthWrite={false} />
            </mesh>
            <FloorBackdrop floor={project.floor} />
            <LaneletRoadsView render={gen.render} highlightRoad={selRoad?.id} />

            {/* Junctions + bend handles */}
            {project.junctions.map((j) => (
              <Handle key={j.id} x={j.x} y={j.y} color={sel?.id === j.id ? '#facc15' : '#38bdf8'} label={j.name}
                active={sel?.id === j.id} onDown={startDrag('junction', j.id)} />
            ))}
            {selRoad?.via.map((v, i) => (
              <Handle key={i} x={v.x} y={v.y} r={0.045} color="#fb923c" onDown={startDrag('via', selRoad.id, i)} />
            ))}

            {/* Light / stop attach points */}
            {(tool === 'light' || tool === 'stop') && approaches.map((a, i) => (
              <mesh key={i} position={[a.x, H, -a.y]} rotation={[-Math.PI / 2, 0, 0]}>
                <ringGeometry args={[0.06, 0.09, 24]} />
                <meshBasicMaterial color="#22d3ee" />
              </mesh>
            ))}
            {gen.render?.lights.map((l) => (
              <group key={l.id} position={[l.x, 0, -l.y]}>
                {['#ff2a2a', '#ffc400', '#18ff4a'].map((c, i) => (
                  <mesh key={c} position={[0, H + 0.01, (i - 1) * 0.045]}><sphereGeometry args={[0.022, 10, 8]} /><meshBasicMaterial color={c} /></mesh>
                ))}
              </group>
            ))}
            {gen.render?.signs.map((s) => (
              <mesh key={s.id} position={[s.x, H + 0.01, -s.y]} rotation={[-Math.PI / 2, 0, 0]}>
                <circleGeometry args={[0.05, 8]} /><meshBasicMaterial color="#c8102e" />
              </mesh>
            ))}

            {/* Selected area / walkway outline, parking names */}
            {sel?.type === 'area' && selected && (
              <Line points={flat([...selected.points, selected.points[0]], H)} color="#facc15" lineWidth={3} />
            )}
            {sel?.type === 'walkway' && selected && <Line points={flat(selected.path, H)} color="#facc15" lineWidth={3} />}
            {project.areas.filter((a) => a.subtype === 'parking' && a.name).map((a) => {
              const cx = a.points.reduce((t, q) => t + q.x, 0) / a.points.length;
              const cy = a.points.reduce((t, q) => t + q.y, 0) / a.points.length;
              return (
                <Html key={`pn${a.id}`} center position={[cx, 0.05, -cy]} style={{ pointerEvents: 'none' }}>
                  <div style={{ ...S.tag, color: '#93c5fd' }}>{a.name}</div>
                </Html>
              );
            })}

            {/* Walkers */}
            {project.pedestrians.map((w) => (
              <group key={w.id} onPointerDown={(e) => { if (tool === 'select') { e.stopPropagation(); setSel({ type: 'ped', id: w.id }); } }}>
                <Line points={flat(w.path, H + 0.005)} color={sel?.id === w.id ? '#facc15' : '#a78bfa'} lineWidth={3} dashed dashSize={0.06} gapSize={0.04} />
                <Handle x={w.path[0].x} y={w.path[0].y} r={0.04} color="#a78bfa" label={w.mode === 'trigger' ? '🚶⚡' : '🚶'} />
              </group>
            ))}

            {/* Obstacles + NPC cars + spawn */}
            {project.obstacles.map((o) => (
              <group key={o.id} position={[o.x, 0, -o.y]} rotation={[0, o.yaw || 0, 0]}
                onPointerDown={startDrag('obs', o.id)}>
                <ObstacleModel kind={o.kind} />
                {sel?.id === o.id && <mesh position={[0, 0.01, 0]} rotation={[-Math.PI / 2, 0, 0]}><ringGeometry args={[0.12, 0.15, 24]} /><meshBasicMaterial color="#facc15" /></mesh>}
              </group>
            ))}
            {project.npcCars.map((n) => {
              const lane = nearestLanePose(gen.graph, n.x, n.y);
              const yaw = lane ? lane.yaw : 0;
              return (
                <group key={n.id} position={[n.x, 0, -n.y]} rotation={[0, yaw, 0]}
                  onPointerDown={(e) => { if (tool === 'select') { e.stopPropagation(); setSel({ type: 'npc', id: n.id }); } }}>
                  <CarModel color={sel?.id === n.id ? '#facc15' : '#f97316'} />
                </group>
              );
            })}
            {project.spawn && (
              <group position={[project.spawn.x, 0, -project.spawn.y]} rotation={[0, project.spawn.yaw, 0]}>
                <CarModel color="#00ff88" />
              </group>
            )}

            {draftLine && draftLine.length >= 2 && (
              <Line points={flat(draftLine, H + 0.01)} lineWidth={2} dashed dashSize={0.08} gapSize={0.05}
                color={{ ped: '#a78bfa', walkway: '#d6d3d1', area: '#34d399' }[draft.kind] || '#facc15'} />
            )}

            <OrbitControls ref={controls} makeDefault enableRotate={false} screenSpacePanning
              mouseButtons={{ LEFT: -1, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.PAN }}
              minDistance={1} maxDistance={40} />
          </Canvas>
          <div style={S.status}>
            {notice
              ? <span style={{ color: '#fbbf24' }}>⚠ {notice}</span>
              : <>{toolInfo.icon} {toolInfo.hint} · wheel zoom · right-drag pan · Ctrl+Z undo</>}
          </div>
        </div>

        {/* Right panel */}
        <div style={S.side}>
          <div style={S.card}>
            <div style={S.cardTitle}>Map</div>
            <div style={S.row}><label style={S.lbl}>Floor</label>
              <select style={S.num} value={project.floor?.preset || ''} onChange={(e) => update((p) => ({ ...p, floor: e.target.value ? { preset: e.target.value } : null }))}>
                <option value="">none</option>
                {Object.entries(FLOOR_PRESETS).map(([k, v]) => <option key={k} value={k}>{v.label}</option>)}
              </select></div>
            {tool === 'area' && (
              <div style={S.row}><label style={S.lbl}>Area to draw</label>
                <select style={S.num} value={areaKind} onChange={(e) => setAreaKind(e.target.value)}>
                  {AREA_SUBTYPES.map((t) => <option key={t.value} value={t.value}>{t.label}</option>)}
                </select></div>
            )}
            {tool === 'obs' && (
              <div style={S.row}><label style={S.lbl}>Obstacle to place</label>
                <select style={S.num} value={obsKind} onChange={(e) => setObsKind(e.target.value)}>
                  {OBSTACLE_KINDS.map((k) => <option key={k} value={k}>{k}</option>)}
                </select></div>
            )}
            <div style={S.row}><label style={S.lbl} title="Junctions are sized so every turn is at least this wide. QCar ≈ 0.48 m; Nav2 plans with 0.5 m.">Min turn radius (m)</label>
              {numIn(project.minTurnRadius ?? DEFAULT_MIN_TURN_RADIUS, (v) => update((p) => ({ ...p, minTurnRadius: v ?? DEFAULT_MIN_TURN_RADIUS })), { step: 0.05, min: 0 })}</div>
            <div style={S.hint}>Spawn: {project.spawn ? `(${project.spawn.x.toFixed(2)}, ${project.spawn.y.toFixed(2)})` : 'not set — use 🚗'}</div>
          </div>

          {panel && (
            <div style={S.card}>
              {panel}
              <button style={{ ...S.btn, marginTop: 8, color: '#fca5a5' }} onClick={deleteSelected}>🗑 Delete</button>
            </div>
          )}

          <div style={S.card}>
            <div style={S.cardTitle}>Check</div>
            {gen.errors.length === 0 && gen.warnings.length === 0 && <div style={{ ...S.hint, color: '#86efac' }}>✓ No problems found</div>}
            {gen.errors.map((m, i) => <div key={`e${i}`} style={S.err}>✗ {m}</div>)}
            {gen.warnings.map((m, i) => <div key={`w${i}`} style={S.warn}>⚠ {m}</div>)}
          </div>

          {report && (
            <div style={S.card}>
              <div style={S.cardTitle}>{report.ok ? '✓ Built with Lanelet2' : '✗ Build failed'}</div>
              {(report.errors || []).map((m, i) => <div key={i} style={S.err}>{m}</div>)}
              {(report.warnings || []).map((m, i) => <div key={i} style={S.warn}>{m}</div>)}
              {report.ok && (
                <div style={S.hint}>
                  {report.lanelets} lanelets · {report.regulatory_elements} regulatory elements.<br />
                  Lanelet2 Map block → map name: <code style={S.code}>{name}</code><br />
                  <span style={{ opacity: 0.7 }}>({(report.files || []).find((f) => f.endsWith('.yaml'))})</span><br />
                  Go To targets: junction names ({project.junctions.map((j) => j.name).join(', ')}).
                </div>
              )}
            </div>
          )}
        </div>
      </div>
    </div>
  );
}

const S = {
  root: { display: 'flex', flexDirection: 'column', height: '100%', color: '#cfe', fontSize: 12 },
  bar: { display: 'flex', alignItems: 'center', gap: 8, padding: '8px 12px', background: '#0a1828', borderBottom: '1px solid #1c3a52', flexShrink: 0, flexWrap: 'wrap' },
  body: { flex: 1, display: 'flex', minHeight: 0 },
  // Scrolls: 13 tools are taller than a laptop screen, which hid the last ones (Spawn).
  tools: { width: 64, background: '#0a1828', borderRight: '1px solid #1c3a52', display: 'flex', flexDirection: 'column', gap: 4, padding: 6, flexShrink: 0, overflowY: 'auto', minHeight: 0, boxSizing: 'border-box' },
  toolBtn: { background: '#0f2236', color: '#9ab', border: '1px solid #1c3a52', borderRadius: 8, padding: '6px 2px', cursor: 'pointer', flexShrink: 0 },
  toolActive: { background: '#12395a', color: '#fff', borderColor: '#38bdf8' },
  side: { width: 270, background: '#0a1828', borderLeft: '1px solid #1c3a52', overflowY: 'auto', padding: 10, display: 'flex', flexDirection: 'column', gap: 10, flexShrink: 0 },
  card: { background: '#0f2236', borderRadius: 8, padding: 10, border: '1px solid #14304a' },
  cardTitle: { fontSize: 12, fontWeight: 700, color: '#7ad4ff', marginBottom: 6 },
  row: { display: 'flex', alignItems: 'center', justifyContent: 'space-between', gap: 8, margin: '4px 0' },
  lbl: { fontSize: 10, color: '#7aa2c0', textTransform: 'uppercase', letterSpacing: '0.04em' },
  num: { width: 110, background: '#0a1828', color: '#cfe', border: '1px solid #1c3a52', borderRadius: 4, padding: '4px 6px', fontSize: 11, boxSizing: 'border-box' },
  sel: { padding: '5px 8px', background: '#0f2236', color: '#cfe', border: '1px solid #1c3a52', borderRadius: 6, fontSize: 12 },
  btn: { padding: '5px 12px', background: '#0f2236', color: '#cfe', border: '1px solid #1c3a52', borderRadius: 6, cursor: 'pointer', fontSize: 12 },
  btnP: { padding: '5px 12px', background: '#10b981', color: '#fff', border: 'none', borderRadius: 6, cursor: 'pointer', fontSize: 12, fontWeight: 700 },
  hint: { fontSize: 10, color: '#5a8aaa', lineHeight: 1.5 },
  err: { fontSize: 11, color: '#fca5a5', margin: '2px 0' },
  warn: { fontSize: 11, color: '#fcd34d', margin: '2px 0' },
  code: { fontSize: 10, color: '#a5f3fc', wordBreak: 'break-all' },
  tag: { background: 'rgba(8,20,34,0.85)', color: '#e0f2fe', fontSize: 10, padding: '1px 5px', borderRadius: 4, whiteSpace: 'nowrap' },
  status: { position: 'absolute', left: 8, bottom: 8, right: 8, background: 'rgba(8,20,34,0.85)', color: '#9ab', fontSize: 11, padding: '4px 8px', borderRadius: 6, pointerEvents: 'none' },
};
