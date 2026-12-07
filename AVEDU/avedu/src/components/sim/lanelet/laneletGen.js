// =============================================================================
// FILE: src/components/sim/lanelet/laneletGen.js
// LAD map project (laneletModel.js) → Lanelet2 lanelets. Pure JS, no Three.js,
// so it runs in the editor, the simulator and in Node tests alike.
//
//   generateLanelets(project) → {
//     spec,     // lanelet build spec → lad_maps builder (writes the .osm)
//     render,   // road surfaces, junction patches, paint, stop lines, light/sign poses
//     graph,    // lanelets with centerlines + successors (NPC cars, spawn snapping)
//     errors, warnings,
//   }
//
// How connectivity works (the part that makes routing work): Lanelet2 treats
// lanelet B as following A when A's bound END points ARE B's bound START points
// (same Point ids). Each road is built from boundary polylines shared by its
// lanes; junction "connector" lanelets reuse the exact end points of the lanes
// they join. Adjacent lanes share their boundary linestring (→ lane changes on
// dashed lines, no crossing the solid centre line).
//
// Lanes: a road from junction a to b has `lanesAB` lanes driving a→b on the
// RIGHT of its centreline and `lanesBA` lanes driving b→a on the left
// (right-hand traffic). Lane index i = 0 is the one next to the centre.
// Frame: map frame (x, y) metres — see laneletModel.js.
// =============================================================================

import { DEFAULT_LANE_WIDTH, DEFAULT_MIN_TURN_RADIUS, ROAD_SUBTYPES } from './laneletModel';

const CAR_SUBTYPES = new Set(ROAD_SUBTYPES.filter((t) => t.cars).map((t) => t.value));
/** Can a car drive this lane under Lanelet2's tagging rules? (subtype inference, or explicit participants) */
const carsAllowed = (subtype, participants) => (participants?.length
  ? participants.includes('vehicle') || participants.includes('vehicle:car')
  : CAR_SUBTYPES.has(subtype || 'road'));

const STEP = 0.05;          // m between generated points
const LIGHT_HEIGHT = 0.25;  // m — traffic-light head height (1:10 scale)
const SIGN_HEIGHT = 0.2;    // m

// ── 2D vector helpers ────────────────────────────────────────────────────────
const sub = (a, b) => [a[0] - b[0], a[1] - b[1]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1]];
const mul = (a, k) => [a[0] * k, a[1] * k];
const len = (a) => Math.hypot(a[0], a[1]);
const unit = (a) => { const l = len(a) || 1; return [a[0] / l, a[1] / l]; };
const leftN = (t) => [-t[1], t[0]];
const angleOf = (v) => Math.atan2(v[1], v[0]);
const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

function cumLen(poly) {
  const s = [0];
  for (let i = 1; i < poly.length; i++) s.push(s[i - 1] + len(sub(poly[i], poly[i - 1])));
  return s;
}

function pointAt(poly, s, cum) {
  if (s <= 0) return poly[0];
  for (let i = 1; i < poly.length; i++) {
    if (cum[i] >= s) {
      const t = (s - cum[i - 1]) / ((cum[i] - cum[i - 1]) || 1);
      return add(poly[i - 1], mul(sub(poly[i], poly[i - 1]), t));
    }
  }
  return poly[poly.length - 1];
}

/** Uniformly resample the stretch [s0, s1] of a polyline (ends included). */
function resample(poly, step, s0 = 0, s1 = null) {
  const cum = cumLen(poly);
  const end = s1 ?? cum[cum.length - 1];
  const n = Math.max(1, Math.round((end - s0) / step));
  const out = [];
  for (let k = 0; k <= n; k++) out.push(pointAt(poly, s0 + ((end - s0) * k) / n, cum));
  return out;
}

/** Centripetal Catmull-Rom through every control point, densely sampled. */
function catmullRom(ctrl) {
  if (ctrl.length === 2) return resample(ctrl, STEP);
  const P = [sub(mul(ctrl[0], 2), ctrl[1]), ...ctrl,
    sub(mul(ctrl[ctrl.length - 1], 2), ctrl[ctrl.length - 2])];
  const dense = [];
  const knot = (a, b) => Math.max(Math.sqrt(len(sub(b, a))), 1e-4);
  for (let i = 1; i < P.length - 2; i++) {
    const [p0, p1, p2, p3] = [P[i - 1], P[i], P[i + 1], P[i + 2]];
    const t0 = 0, t1 = t0 + knot(p0, p1), t2 = t1 + knot(p1, p2), t3 = t2 + knot(p2, p3);
    const lerp = (a, b, ta, tb, t) => add(mul(a, (tb - t) / (tb - ta)), mul(b, (t - ta) / (tb - ta)));
    const n = Math.max(4, Math.ceil((len(sub(p2, p1)) / STEP) * 2));
    for (let k = i === 1 ? 0 : 1; k <= n; k++) {
      const t = t1 + ((t2 - t1) * k) / n;
      const A1 = lerp(p0, p1, t0, t1, t), A2 = lerp(p1, p2, t1, t2, t), A3 = lerp(p2, p3, t2, t3, t);
      const B1 = lerp(A1, A2, t0, t2, t), B2 = lerp(A2, A3, t1, t3, t);
      dense.push(lerp(B1, B2, t1, t2, t));
    }
  }
  return resample(dense, STEP);
}

function offsetPoly(poly, off) {
  return poly.map((p, i) => {
    const a = poly[Math.max(0, i - 1)], b = poly[Math.min(poly.length - 1, i + 1)];
    return add(p, mul(leftN(unit(sub(b, a))), off));
  });
}

function hermite(p0, m0, p1, m1, n) {
  const out = [];
  for (let k = 0; k <= n; k++) {
    const s = k / n, s2 = s * s, s3 = s2 * s;
    out.push(add(add(mul(p0, 2 * s3 - 3 * s2 + 1), mul(m0, s3 - 2 * s2 + s)),
      add(mul(p1, -2 * s3 + 3 * s2), mul(m1, s3 - s2))));
  }
  return out;
}

function convexHull(pts) {
  const p = [...pts].sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  if (p.length < 3) return p;
  const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lower = [], upper = [];
  for (const q of p) { while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], q) <= 0) lower.pop(); lower.push(q); }
  for (const q of [...p].reverse()) { while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], q) <= 0) upper.pop(); upper.push(q); }
  return lower.slice(0, -1).concat(upper.slice(0, -1));
}

const kmh = (mps) => `${(mps * 3.6).toFixed(2)} km/h`;

/** Full (untrimmed) road centreline as [[x, y]] — editor picking / splitting. */
export function roadCenterline(project, road) {
  const J = (id) => project.junctions.find((j) => j.id === id);
  const a = J(road.a), b = J(road.b);
  if (!a || !b) return [];
  return catmullRom([[a.x, a.y], ...(road.via || []).map((p) => [p.x, p.y]), [b.x, b.y]]);
}

/** Closest point of a polyline: { d, s (arc length), x, y }. */
export function projectOnPolyline(poly, x, y) {
  let best = null, acc = 0;
  for (let i = 1; i < poly.length; i++) {
    const a = poly[i - 1], ab = sub(poly[i], a), L = len(ab) || 1e-9;
    const t = Math.min(1, Math.max(0, ((x - a[0]) * ab[0] + (y - a[1]) * ab[1]) / (L * L)));
    const p = add(a, mul(ab, t)), d = len(sub([x, y], p));
    if (!best || d < best.d) best = { d, s: acc + t * L, x: p[0], y: p[1] };
    acc += L;
  }
  return best;
}

// ── Generator ────────────────────────────────────────────────────────────────
export function generateLanelets(project) {
  const errors = [], warnings = [];
  let nextId = 1;
  const newId = () => nextId++;

  const points = [];       // { id, xy:[x,y], z }
  const linestrings = [];  // { id, pts:[point], attrs }
  const lanelets = [];     // see pushLanelet
  const regs = [];
  const render = {
    roads: [], junctions: [], paint: [], stopLines: [], lights: [], signs: [],
    crosswalks: [], walkways: [], areas: [],
  };
  const roadGeom = new Map();   // road id → { tr: trimmed centreline, W: road width }

  const mkPoint = (xy, z = 0) => { const p = { id: newId(), xy, z }; points.push(p); return p; };
  const mkLs = (pts, attrs) => { const l = { id: newId(), pts, attrs }; linestrings.push(l); return l; };
  const paint = (poly, color, dashed, width = 0.018) => render.paint.push({ pts: poly, color, dashed, width });

  const junctions = new Map((project.junctions || []).map((j) => [j.id, j]));
  const roads = (project.roads || []).filter((r) => {
    if (!junctions.has(r.a) || !junctions.has(r.b)) { errors.push(`Road ${r.id} references a missing junction`); return false; }
    if ((r.lanesAB | 0) + (r.lanesBA | 0) <= 0) { errors.push(`Road ${r.id} has no lanes`); return false; }
    if (r.a === r.b && (r.via || []).length < 2) { errors.push(`Road ${r.id} loops back to its own junction — give it at least 2 bend points`); return false; }
    return true;
  });

  // Degree, widest road and the directions roads leave each junction in →
  // how far roads must stop short of its centre.
  const degree = new Map(), maxWidth = new Map(), dirs = new Map();
  const roadWidth = (r) => ((r.lanesAB | 0) + (r.lanesBA | 0)) * (r.laneWidth || DEFAULT_LANE_WIDTH);
  for (const r of roads) {
    const ctrl = [r.a, ...(r.via || []).map((p) => [p.x, p.y]), r.b]
      .map((c) => (typeof c === 'string' ? [junctions.get(c).x, junctions.get(c).y] : c));
    for (const [jid, from, to] of [[r.a, ctrl[0], ctrl[1]], [r.b, ctrl.at(-1), ctrl.at(-2)]]) {
      degree.set(jid, (degree.get(jid) || 0) + 1);
      maxWidth.set(jid, Math.max(maxWidth.get(jid) || 0, roadWidth(r)));
      dirs.set(jid, [...(dirs.get(jid) || []), unit(sub(to, from))]);
    }
  }
  // How far roads stop short of a junction's centre (the "setback"). Two rules,
  // for every pair of roads meeting at angle φ (deflection θ = π − φ):
  //  1. no overlap: (W/2)/tan(φ/2) — overlapping road ends fold a connector's
  //     inner bound back on itself and Lanelet2 can no longer link it;
  //  2. drivable turns: (R_min + W/4)·tan(θ/2) — the tightest (inside) lane's
  //     turn must have at least the car's turning radius. Without it, turns are
  //     tighter than a real QCar can steer: Nav2's Smac planner finds no path
  //     and path followers only make it by cutting the corner.
  // R_min = project.minTurnRadius (default 0.6 m ≈ Quanser SDCS inner lanes;
  // QCar: 0.26 m / tan(0.5 rad) ≈ 0.48 m).
  const rMin = Math.max(0, +(project.minTurnRadius ?? DEFAULT_MIN_TURN_RADIUS));
  const radius = (jid) => {
    const j = junctions.get(jid), d = degree.get(jid) || 0;
    if (d < 2) return 0;
    const W = maxWidth.get(jid);
    let need = d >= 3 ? 0.6 * W : 0.1;
    const ds = dirs.get(jid);
    for (let p = 0; p < ds.length; p++) for (let q = p + 1; q < ds.length; q++) {
      const phi = Math.acos(Math.max(-1, Math.min(1, ds[p][0] * ds[q][0] + ds[p][1] * ds[q][1])));
      if (phi < 1e-3) continue;   // overlapping roads — reported elsewhere
      need = Math.max(need, (W / 2) / Math.tan(phi / 2) + 0.05);
      const theta = Math.PI - phi;
      if (theta > 0.05) need = Math.max(need, (rMin + W / 4) * Math.tan(theta / 2));
    }
    if (j?.radius != null) return Math.max(+j.radius, Math.min(need, 0.1));
    return Math.min(need, 2.0);
  };

  // ── Roads → lanes ──────────────────────────────────────────────────────────
  const lanes = [];   // { lanelet, road, dir, i, start:{junction, roadEnd, left, right, head}, end:{…} }
  for (const r of roads) {
    const ja = junctions.get(r.a), jb = junctions.get(r.b);
    const ctrl = [[ja.x, ja.y], ...(r.via || []).map((p) => [p.x, p.y]), [jb.x, jb.y]];
    const center = catmullRom(ctrl);
    const total = cumLen(center).at(-1);
    const ra = radius(r.a), rb = radius(r.b);
    if (total - ra - rb < 0.1) {
      errors.push(`Road ${r.id} is too short for its junctions (${total.toFixed(2)} m, needs > ${(ra + rb + 0.1).toFixed(2)} m)`);
      continue;
    }
    const tr = resample(center, STEP, ra, total - rb);
    const w = r.laneWidth || DEFAULT_LANE_WIDTH;
    const nBA = r.lanesBA | 0, nAB = r.lanesAB | 0, n = nAB + nBA, W = n * w;

    // Boundary k (k = 0 … n), left → right when looking a→b.
    const B = [];
    for (let k = 0; k <= n; k++) {
      const poly = offsetPoly(tr, W / 2 - k * w);
      const pts = poly.map((xy) => mkPoint(xy));
      const edge = k === 0 || k === n, centre = k === nBA && !edge;
      B.push(mkLs(pts, { type: 'line_thin', subtype: edge || centre ? 'solid' : 'dashed' }));
      if (edge) paint(poly, 'white', false);
      else if (centre) paint(poly, 'yellow', true);
      else paint(poly, 'white', true);
    }
    render.roads.push({ road: r.id, subtype: r.subtype || 'road', left: B[0].pts.map((p) => p.xy), right: B[n].pts.map((p) => p.xy) });
    roadGeom.set(r.id, { tr, W });

    const headStart = unit(sub(tr[1], tr[0])), headEnd = unit(sub(tr.at(-1), tr.at(-2)));
    for (let k = 0; k < n; k++) {
      const ba = k < nBA;
      const L = B[k], R = B[k + 1];
      const lane = {
        road: r.id, dir: ba ? 'ba' : 'ab', i: ba ? nBA - 1 - k : k - nBA, speedLimit: r.speedLimit ?? null,
        subtype: r.subtype || 'road', location: r.location || 'urban', name: r.name || '',
        participants: r.participants?.length ? r.participants : null,
        left: ba ? { ls: R, inv: true } : { ls: L, inv: false },
        right: ba ? { ls: L, inv: true } : { ls: R, inv: false },
        start: ba
          ? { junction: r.b, roadEnd: 'b', left: R.pts.at(-1), right: L.pts.at(-1), head: mul(headEnd, -1) }
          : { junction: r.a, roadEnd: 'a', left: L.pts[0], right: R.pts[0], head: headStart },
        end: ba
          ? { junction: r.a, roadEnd: 'a', left: R.pts[0], right: L.pts[0], head: mul(headStart, -1) }
          : { junction: r.b, roadEnd: 'b', left: L.pts.at(-1), right: R.pts.at(-1), head: headEnd },
      };
      lane.lanelet = pushLanelet(lane.left, lane.right, {
        kind: 'lane', road: r.id, dir: lane.dir, lane: lane.i,
        from: lane.start.junction, to: lane.end.junction, speedLimit: lane.speedLimit,
        subtype: lane.subtype, location: lane.location, name: lane.name, participants: lane.participants,
      });
      lanes.push(lane);
    }
  }

  function pushLanelet(left, right, meta) {
    // lad_from/lad_to carry junction NAMES ("J3") — the Go To block's targets.
    const jname = (jid) => junctions.get(jid)?.name || jid;
    // Lanelet2 tagging: subtype + location drive the inferred participants and
    // speed; explicit participant:* tags (if any) replace that inference.
    const subtype = meta.subtype || 'road';
    const attrs = { type: 'lanelet', subtype, one_way: meta.oneWay === false ? 'no' : 'yes' };
    if (['road', 'highway', 'bus_lane', 'exit'].includes(subtype)) attrs.location = meta.location || 'urban';
    for (const p of meta.participants || []) attrs[`participant:${p}`] = 'yes';
    if (meta.name) attrs.road_name = meta.name;
    if (meta.from) Object.assign(attrs, { lad_from: jname(meta.from), lad_to: jname(meta.to) });
    if (meta.road) Object.assign(attrs, { lad_road: meta.road, lad_dir: meta.dir, lad_lane: String(meta.lane) });
    if (meta.turn) attrs.turn_direction = meta.turn;
    if (meta.speedLimit != null && meta.speedLimit > 0) attrs.speed_limit = kmh(meta.speedLimit);
    const lp = (b) => (b.inv ? [...b.ls.pts].reverse() : b.ls.pts);
    const lpts = lp(left), rpts = lp(right);
    const centerline = lpts.map((p, idx) => mul(add(p.xy, rpts[idx].xy), 0.5));
    const forCars = meta.forCars ?? carsAllowed(subtype, meta.participants);
    const ll = { id: newId(), left, right, attrs, regs: [], meta, centerline, length: cumLen(centerline).at(-1), next: [], forCars };
    lanelets.push(ll);
    return ll;
  }

  // ── Junction connectors ────────────────────────────────────────────────────
  for (const jid of junctions.keys()) {
    const d = degree.get(jid) || 0;
    if (d === 0) { warnings.push(`Junction ${jid} has no roads`); continue; }
    if (d === 1) { warnings.push(`Junction ${jid} is a dead end — routes can't continue past it`); continue; }
    const incoming = lanes.filter((l) => l.end.junction === jid);
    const outgoing = lanes.filter((l) => l.start.junction === jid);
    const hullPts = [];
    for (const a of incoming) {
      hullPts.push(a.end.left.xy, a.end.right.xy);
      for (const b of outgoing) {
        if (a.road === b.road && a.end.roadEnd === b.start.roadEnd) continue;  // U-turn
        const turn = wrap(angleOf(b.start.head) - angleOf(a.end.head));
        if (Math.abs(turn) > (160 * Math.PI) / 180) continue;                   // U-turn-like
        const cIn = mul(add(a.end.left.xy, a.end.right.xy), 0.5);
        const cOut = mul(add(b.start.left.xy, b.start.right.xy), 0.5);
        const chord = len(sub(cOut, cIn));
        const nSeg = Math.max(3, Math.ceil((chord * 1.3) / STEP));
        // Tangent length per bound from that bound's OWN chord: the inner bound
        // of a tight turn is much shorter, and the centre's tangent would make
        // it loop over itself (Lanelet2 then can't link the connector).
        // 2·tan(θ/4)/sin(θ/2) × chord makes the cubic follow a circular arc of
        // deflection θ (1.17 at 90°, → 1 when straight); a shorter tangent
        // sharpens the middle of the turn below the junction's design radius.
        const th = Math.abs(turn);
        const arcFactor = th > 1e-3 ? (2 * Math.tan(th / 4)) / Math.sin(th / 2) : 1;
        const curve = (p0, p1) => {
          const k = Math.max(len(sub(p1.xy, p0.xy)), 0.02) * arcFactor;
          return hermite(p0.xy, mul(a.end.head, k), p1.xy, mul(b.start.head, k), nSeg);
        };
        const lp = curve(a.end.left, b.start.left), rp = curve(a.end.right, b.start.right);
        const inner = (poly) => poly.slice(1, -1).map((xy) => mkPoint(xy));
        const continuation = d === 2;
        const boundAttrs = continuation ? { type: 'line_thin', subtype: 'solid' } : { type: 'virtual' };
        const L = mkLs([a.end.left, ...inner(lp), b.start.left], { ...boundAttrs });
        const R = mkLs([a.end.right, ...inner(rp), b.start.right], { ...boundAttrs });
        const turnDir = Math.abs(turn) < Math.PI / 6 ? 'straight' : turn > 0 ? 'left' : 'right';
        const limits = [a.speedLimit, b.speedLimit].filter((v) => v != null && v > 0);
        const conn = pushLanelet({ ls: L, inv: false }, { ls: R, inv: false }, {
          kind: 'connector', junction: jid, from: jid, to: jid, turn: turnDir,
          speedLimit: limits.length ? Math.min(...limits) : null,
          // A connector joining two lanes of the same kind is that kind too.
          subtype: a.subtype === b.subtype ? a.subtype : 'road',
          location: a.location,
          participants: JSON.stringify(a.participants) === JSON.stringify(b.participants) ? a.participants : null,
          forCars: a.lanelet.forCars && b.lanelet.forCars,
        });
        conn.attrs.lad_junction = jid;
        a.lanelet.next.push(conn.id);
        conn.next.push(b.lanelet.id);
        if (continuation) {
          // Keep the road's paint flowing through a simple bend/joint.
          const outermost = (lane) => lane.i === lanes.filter((x) => x.road === lane.road && x.dir === lane.dir).length - 1;
          if (outermost(a)) paint(rp, 'white', false);
          if (a.i === 0) paint(lp, lanes.some((x) => x.road === a.road && x.dir !== a.dir) ? 'yellow' : 'white', true);
        }
      }
    }
    for (const b of outgoing) hullPts.push(b.start.left.xy, b.start.right.xy);
    if (d >= 3 && hullPts.length >= 3) render.junctions.push({ junction: jid, poly: convexHull(hullPts) });
  }

  // ── Traffic lights + stop signs (regulatory elements) ──────────────────────
  const approachLanes = (roadId, end) => {
    const r = roads.find((x) => x.id === roadId);
    if (!r) return null;
    return lanes
      .filter((l) => l.road === roadId && l.end.roadEnd === end)
      .sort((p, q) => p.i - q.i);   // i = 0 is the leftmost lane in driving direction
  };
  const approachGeometry = (al) => {
    const head = al[0].end.head;
    const right = mul(leftN(head), -1);
    const stopPts = [al[0].end.left, al.at(-1).end.right];
    // Pole just outside the right edge, a little before the stop line.
    const base = add(add(al.at(-1).end.right.xy, mul(right, 0.12)), mul(head, -0.05));
    return { head, right, stopPts, base, yaw: angleOf(head) + Math.PI /* faces oncoming traffic */ };
  };
  const phaseGroup = (head) => {
    const a = ((angleOf(head) % Math.PI) + Math.PI) % Math.PI;      // fold opposite directions
    return Math.floor((a + Math.PI / 4) / (Math.PI / 2)) % 2;
  };

  const attachReg = (item, kind) => {
    const al = approachLanes(item.road, item.end);
    if (!al || !al.length) { errors.push(`${kind === 'traffic_light' ? 'Traffic light' : 'Stop sign'} ${item.id}: no lane drives into that road end`); return; }
    const g = approachGeometry(al);
    const stop = mkLs(g.stopPts, { type: 'stop_line' });
    const across = mul(g.right, 0.03);
    const z = kind === 'traffic_light' ? LIGHT_HEIGHT : SIGN_HEIGHT;
    const head = mkLs([mkPoint(sub(g.base, across), z), mkPoint(add(g.base, across), z)],
      kind === 'traffic_light'
        ? { type: 'traffic_light', subtype: 'red_yellow_green', height: '0.12' }
        : { type: 'traffic_sign', subtype: 'de206' });
    const reg = { id: newId(), kind, head, stop, lanelets: al.map((l) => l.lanelet.id), itemId: item.id };
    regs.push(reg);
    for (const l of al) l.lanelet.regs.push(reg.id);
    const junction = roads.find((x) => x.id === item.road)[item.end];
    render.stopLines.push({ pts: g.stopPts.map((p) => p.xy), itemId: item.id });
    const pose = { id: item.id, junction, x: g.base[0], y: g.base[1], z, yaw: g.yaw, lanelets: reg.lanelets };
    if (kind === 'traffic_light') render.lights.push({ ...pose, group: phaseGroup(g.head) });
    else render.signs.push(pose);
  };
  for (const l of project.lights || []) attachReg(l, 'traffic_light');
  for (const s of project.stopSigns || []) attachReg(s, 'stop_sign');

  // ── Crosswalks: lanelet subtype=crosswalk across a road (pedestrians) ──────
  for (const cw of project.crosswalks || []) {
    const geo = roadGeom.get(cw.road);
    if (!geo) { errors.push(`Crosswalk ${cw.id}: its road is gone`); continue; }
    const cum = cumLen(geo.tr), L = cum.at(-1);
    const sAt = Math.min(0.92, Math.max(0.08, +cw.t || 0.5)) * L;
    const c = pointAt(geo.tr, sAt, cum);
    const u = unit(sub(pointAt(geo.tr, Math.min(L, sAt + 0.05), cum), pointAt(geo.tr, Math.max(0, sAt - 0.05), cum)));
    const nL = leftN(u), half = geo.W / 2 + 0.04, w = Math.max(0.15, +cw.width || 0.3);
    // Walking direction = across the road (+nL); its left side is −u.
    const across = (off) => [add(add(c, mul(u, off)), mul(nL, -half)), add(add(c, mul(u, off)), mul(nL, half))];
    const Lb = mkLs(across(-w / 2).map((xy) => mkPoint(xy)), { type: 'line_thin', subtype: 'dashed' });
    const Rb = mkLs(across(w / 2).map((xy) => mkPoint(xy)), { type: 'line_thin', subtype: 'dashed' });
    const ll = pushLanelet({ ls: Lb, inv: false }, { ls: Rb, inv: false },
      { kind: 'crosswalk', subtype: 'crosswalk', oneWay: false, forCars: false });
    ll.attrs.lad_crosswalk = cw.id;
    const bars = [];
    for (let k = -half + 0.03; k <= half - 0.03; k += 0.075) {
      const m = add(c, mul(nL, k)), du = mul(u, w / 2), dn = mul(nL, 0.0175);
      bars.push([add(sub(m, du), dn), add(add(m, du), dn), sub(add(m, du), dn), sub(sub(m, du), dn)]);
    }
    render.crosswalks.push({ id: cw.id, bars });
  }

  // ── Walkways: lanelet subtype=walkway (pedestrians, both directions) ──────
  for (const wk of project.walkways || []) {
    if ((wk.path || []).length < 2) { warnings.push(`Walkway ${wk.id} needs at least 2 points`); continue; }
    const line = resample(wk.path.map((q) => [q.x, q.y]), STEP);
    const w = Math.max(0.1, +wk.width || 0.25);
    const left = offsetPoly(line, w / 2), right = offsetPoly(line, -w / 2);
    pushLanelet({ ls: mkLs(left.map((xy) => mkPoint(xy)), { type: 'curbstone', subtype: 'low' }), inv: false },
      { ls: mkLs(right.map((xy) => mkPoint(xy)), { type: 'curbstone', subtype: 'low' }), inv: false },
      { kind: 'walkway', subtype: 'walkway', oneWay: false, forCars: false }).attrs.lad_walkway = wk.id;
    render.walkways.push({ id: wk.id, left, right });
  }

  // ── Areas: type=multipolygon (parking, building, vegetation, …) ────────────
  const areaSpecs = [];
  const parkingNames = new Set();
  for (const ar of project.areas || []) {
    if ((ar.points || []).length < 3) { warnings.push(`Area ${ar.id} needs at least 3 points`); continue; }
    const poly = ar.points.map((q) => [q.x, q.y]);
    const ring = poly.map((xy) => mkPoint(xy));
    const attrs = { type: 'multipolygon', subtype: ar.subtype || 'freespace' };
    const cx = poly.reduce((t, q) => t + q[0], 0) / poly.length, cy = poly.reduce((t, q) => t + q[1], 0) / poly.length;
    if (attrs.subtype === 'parking' && ar.name) {
      if (parkingNames.has(ar.name)) warnings.push(`Two parking areas are both called ${ar.name}`);
      parkingNames.add(ar.name);
      // Same tags as the SDCS stalls: what a parking planner needs.
      const entry = ar.stall ? mul(add(poly[0], poly[1]), 0.5) : [cx, cy];
      Object.assign(attrs, {
        lad_parking: ar.name, lad_kind: ar.stall?.kind || 'lot',
        lad_center: `${cx.toFixed(3)},${cy.toFixed(3)}`, lad_entry: `${entry[0].toFixed(3)},${entry[1].toFixed(3)}`,
      });
      if (ar.stall) attrs.lad_yaw = (+ar.stall.yaw).toFixed(4);
    }
    areaSpecs.push({ id: newId(), outline: newId(), ring: ring.map((q) => q.id), attrs });
    render.areas.push({ id: ar.id, subtype: attrs.subtype, poly, name: ar.name || '' });
  }

  // ── Outputs ────────────────────────────────────────────────────────────────
  const spec = {
    points: points.map((p) => [p.id, +p.xy[0].toFixed(5), +p.xy[1].toFixed(5), p.z]),
    linestrings: linestrings.map((l) => ({ id: l.id, pts: l.pts.map((p) => p.id), attrs: l.attrs })),
    lanelets: lanelets.map((l) => ({
      id: l.id, attrs: l.attrs, regs: l.regs,
      left: [l.left.ls.id, l.left.inv], right: [l.right.ls.id, l.right.inv],
    })),
    regs: regs.map((r) => ({ id: r.id, kind: r.kind, head: r.head.id, stop: r.stop.id })),
    areas: areaSpecs,
  };
  const graph = {
    lanelets: lanelets.map((l) => ({
      id: l.id, kind: l.meta.kind, road: l.meta.road ?? null, dir: l.meta.dir ?? null,
      lane: l.meta.lane ?? null, junction: l.meta.junction ?? null,
      centerline: l.centerline, length: l.length, next: l.next, regs: l.regs,
      speedLimit: l.meta.speedLimit ?? null, forCars: l.forCars, subtype: l.attrs.subtype,
    })),
  };
  for (const l of graph.lanelets) {
    if (!l.next.length && l.kind === 'lane' && (degree.get(lanes.find((x) => x.lanelet.id === l.id)?.end.junction) || 0) >= 2) {
      warnings.push(`Lane ${l.id} (${l.road} ${l.dir}) has no way out of its junction`);
    }
  }
  return { spec, render, graph, errors, warnings };
}

/** Nearest lane position to (x, y): { lanelet, s, x, y, yaw } — spawn snapping, NPC placement. */
export function nearestLanePose(graph, x, y, { lanesOnly = true } = {}) {
  let best = null;
  for (const l of graph.lanelets) {
    if (lanesOnly && (l.kind !== 'lane' || l.forCars === false)) continue;
    const c = l.centerline;
    let s = 0;
    for (let i = 1; i < c.length; i++) {
      const a = c[i - 1], b = c[i], ab = sub(b, a), L = len(ab) || 1e-9;
      const t = Math.min(1, Math.max(0, ((x - a[0]) * ab[0] + (y - a[1]) * ab[1]) / (L * L)));
      const p = add(a, mul(ab, t)), d = len(sub([x, y], p));
      if (!best || d < best.d) best = { d, lanelet: l.id, s: s + t * L, x: p[0], y: p[1], yaw: angleOf(ab) };
      s += L;
    }
  }
  return best;
}
