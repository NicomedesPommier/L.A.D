// =============================================================================
// FILE: src/components/sim/lanelet/MapActors.jsx
// Everything that lives on a LAD map besides the roads, for the SIMULATOR:
//
//   <TrafficLights>  timed lights (trafficLogic.js) + ROS ground truth on
//                    <ns>/traffic_lights (std_msgs/String JSON, 4 Hz)
//   <StopSigns>      static signs at their stop lines
//   <Pedestrians>    'loop' walkers and 'trigger' walkers (cross when the car
//                    comes within triggerDistance)
//   <Obstacles>      cones / boxes / parked cars / walls (fixed colliders)
//   <NpcCars>        cars that drive the lane graph, stop at red lights, stop
//                    signs and behind other cars (incl. the QCar)
//
// Physics: pedestrians, NPC cars and obstacles carry a 0.4 m tall invisible
// collider column. The QCar's LIDAR scans at ≈0.28 m (body origin 0.10 m +
// 0.18 m offset); 1:10-scale people (~0.18 m) and cars (~0.15 m) would
// otherwise be invisible to /scan.
//
// Frame: map (x, y) → Three.js (x, h, -y); a map heading θ is a Three.js
// rotation of θ about +Y (forward +X → (cos θ, 0, -sin θ)).
// Must be inside <Canvas>, <Physics> (for the bodies) and <ROSProvider>.
// =============================================================================
import React, { useContext, useEffect, useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import { RigidBody, CuboidCollider } from '@react-three/rapier';
import * as THREE from 'three';
import { ROSContext } from '../ROSContext';
import { CG_WORLD } from '../../simulator/QCarBody';
import { timingFor, lightState } from './trafficLogic';

const PROXY_H = 0.4;           // collider column height (see header)
const LAMP_R = 0.022;
const LAMP_COLORS = { red: '#ff2a2a', yellow: '#ffc400', green: '#18ff4a' };
const DARK = '#1b1b1b';

const carMapPose = (carRef) => {
  try {
    const t = carRef?.current?.translation();
    return t ? { x: t.x, y: -t.z } : null;
  } catch { return null; }
};

// ── Traffic lights ───────────────────────────────────────────────────────────
function TrafficLightModel({ light, project }) {
  const lamps = useRef({});
  const timing = useMemo(() => timingFor(project, light.junction), [project, light.junction]);
  useFrame(({ clock }) => {
    const s = lightState(timing, light.group, clock.elapsedTime);
    for (const c of ['red', 'yellow', 'green']) {
      const m = lamps.current[c];
      if (m) m.color.set(c === s ? LAMP_COLORS[c] : DARK);
    }
  });
  return (
    <group position={[light.x, 0, -light.y]} rotation={[0, light.yaw, 0]}>
      <mesh position={[0, light.z / 2, 0]} castShadow>
        <cylinderGeometry args={[0.008, 0.008, light.z, 8]} />
        <meshStandardMaterial color="#3a3a3a" />
      </mesh>
      <mesh position={[0, light.z + 0.05, 0]} castShadow>
        <boxGeometry args={[0.04, 0.17, 0.065]} />
        <meshStandardMaterial color="#141414" />
      </mesh>
      {['red', 'yellow', 'green'].map((c, i) => (
        <mesh key={c} position={[0.021, light.z + 0.105 - i * 0.055, 0]}>
          <sphereGeometry args={[LAMP_R, 16, 12]} />
          {/* Unlit so the camera sees the exact, fully saturated colour. */}
          <meshBasicMaterial ref={(m) => { lamps.current[c] = m; }} color={DARK} />
        </mesh>
      ))}
    </group>
  );
}

export function TrafficLights({ lights, project, namespace = '' }) {
  const { advertise, connected } = useContext(ROSContext);
  const topic = useRef(null);
  const last = useRef(0);
  const topicName = namespace ? `${namespace}/traffic_lights` : '/traffic_lights';

  useEffect(() => {
    if (!connected || !advertise || !lights.length) return undefined;
    const t = advertise(topicName, 'std_msgs/String', { queue_size: 1 });
    topic.current = t;
    return () => { t.unadvertise(); topic.current = null; };
  }, [connected, advertise, topicName, lights.length]);

  useFrame(({ clock }) => {
    if (!topic.current || clock.elapsedTime - last.current < 0.25) return;
    last.current = clock.elapsedTime;
    topic.current.publish({
      data: JSON.stringify({
        t: +clock.elapsedTime.toFixed(2),
        lights: lights.map((l) => ({
          id: l.id, junction: l.junction, group: l.group, lanelets: l.lanelets,
          state: lightState(timingFor(project, l.junction), l.group, clock.elapsedTime),
          x: +l.x.toFixed(3), y: +l.y.toFixed(3),
        })),
      }),
    });
  });

  return lights.map((l) => <TrafficLightModel key={l.id} light={l} project={project} />);
}

// ── Stop signs ───────────────────────────────────────────────────────────────
export function StopSigns({ signs }) {
  return signs.map((s) => (
    <group key={s.id} position={[s.x, 0, -s.y]} rotation={[0, s.yaw, 0]}>
      <mesh position={[0, s.z / 2, 0]} castShadow>
        <cylinderGeometry args={[0.006, 0.006, s.z, 8]} />
        <meshStandardMaterial color="#9a9a9a" />
      </mesh>
      <mesh position={[0.008, s.z + 0.035, 0]} rotation={[0, 0, Math.PI / 2]} castShadow>
        <cylinderGeometry args={[0.04, 0.04, 0.006, 8]} />
        <meshStandardMaterial color="#c8102e" />
      </mesh>
    </group>
  ));
}

// ── Pedestrians ──────────────────────────────────────────────────────────────
const SHIRTS = ['#2563eb', '#db2777', '#16a34a', '#ea580c', '#7c3aed'];

function PersonModel({ color }) {
  return (
    <group>
      <mesh position={[0, 0.04, 0.012]} castShadow><boxGeometry args={[0.018, 0.08, 0.016]} /><meshStandardMaterial color="#1f2937" /></mesh>
      <mesh position={[0, 0.04, -0.012]} castShadow><boxGeometry args={[0.018, 0.08, 0.016]} /><meshStandardMaterial color="#1f2937" /></mesh>
      <mesh position={[0, 0.115, 0]} castShadow><boxGeometry args={[0.026, 0.07, 0.05]} /><meshStandardMaterial color={color} /></mesh>
      <mesh position={[0, 0.165, 0]} castShadow><sphereGeometry args={[0.016, 12, 10]} /><meshStandardMaterial color="#e0ac69" /></mesh>
    </group>
  );
}

function polyLengths(path) {
  const s = [0];
  for (let i = 1; i < path.length; i++) s.push(s[i - 1] + Math.hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y));
  return s;
}

function poseOnPath(path, cum, d) {
  for (let i = 1; i < path.length; i++) {
    if (cum[i] >= d || i === path.length - 1) {
      const seg = cum[i] - cum[i - 1] || 1e-9, t = Math.min(1, Math.max(0, (d - cum[i - 1]) / seg));
      const a = path[i - 1], b = path[i];
      return { x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t, yaw: Math.atan2(b.y - a.y, b.x - a.x) };
    }
  }
  return { x: path[0].x, y: path[0].y, yaw: 0 };
}

function Pedestrian({ ped, index, carRef }) {
  const body = useRef(null);
  const st = useRef({ d: 0, dir: 1, wait: ped.mode === 'loop' ? 0 : Infinity, armed: true });
  const cum = useMemo(() => polyLengths(ped.path), [ped.path]);
  const total = cum[cum.length - 1];
  const q = useMemo(() => new THREE.Quaternion(), []);

  useFrame((_, dt) => {
    const b = body.current;
    if (!b || total <= 0) return;
    const s = st.current;
    dt = Math.min(dt, 0.1);
    if (ped.mode === 'trigger') {
      // Wait at the current end until the car comes close, then cross once.
      const car = carMapPose(carRef);
      const here = s.dir > 0 ? ped.path[0] : ped.path[ped.path.length - 1];
      const near = car && Math.hypot(car.x - here.x, car.y - here.y) < (ped.triggerDistance || 1);
      if (s.wait === Infinity && near && s.armed) { s.wait = 0; s.armed = false; }
      if (!near) s.armed = true;
    }
    if (s.wait > 0 && s.wait !== Infinity) s.wait -= dt;
    else if (s.wait <= 0) {
      s.d += s.dir * (ped.speed || 0.12) * dt;
      if (s.d >= total || s.d <= 0) {
        s.d = Math.min(total, Math.max(0, s.d));
        s.dir = -s.dir;
        s.wait = ped.mode === 'loop' ? (ped.pause ?? 2) : Infinity;
      }
    }
    const p = poseOnPath(ped.path, cum, s.d);
    const yaw = s.dir > 0 ? p.yaw : p.yaw + Math.PI;
    b.setNextKinematicTranslation({ x: p.x, y: 0, z: -p.y });
    b.setNextKinematicRotation(q.setFromAxisAngle(THREE.Object3D.DEFAULT_UP, yaw));
  });

  const start = ped.path[0] || { x: 0, y: 0 };
  return (
    <RigidBody ref={body} type="kinematicPosition" position={[start.x, 0, -start.y]} colliders={false}>
      <CuboidCollider args={[0.03, PROXY_H / 2, 0.04]} position={[0, PROXY_H / 2, 0]} collisionGroups={CG_WORLD} />
      <PersonModel color={SHIRTS[index % SHIRTS.length]} />
    </RigidBody>
  );
}

export function Pedestrians({ pedestrians, carRef }) {
  return pedestrians.filter((p) => p.path?.length >= 2)
    .map((p, i) => <Pedestrian key={p.id} ped={p} index={i} carRef={carRef} />);
}

// ── Obstacles ────────────────────────────────────────────────────────────────
export const OBSTACLE_SPECS = {
  cone:      { size: [0.06, 0.08, 0.06], color: '#f97316' },
  box:       { size: [0.16, 0.12, 0.16], color: '#b45309' },
  parkedCar: { size: [0.42, 0.15, 0.19], color: '#64748b' },
  wall:      { size: [0.6, 0.12, 0.04], color: '#d4d4d4' },
};

export function ObstacleModel({ kind }) {
  const spec = OBSTACLE_SPECS[kind] || OBSTACLE_SPECS.box;
  if (kind === 'cone') {
    return (
      <mesh position={[0, 0.04, 0]} castShadow>
        <coneGeometry args={[0.03, 0.08, 16]} />
        <meshStandardMaterial color={spec.color} />
      </mesh>
    );
  }
  if (kind === 'parkedCar') return <CarModel color={spec.color} />;
  return (
    <mesh position={[0, spec.size[1] / 2, 0]} castShadow receiveShadow>
      <boxGeometry args={spec.size} />
      <meshStandardMaterial color={spec.color} />
    </mesh>
  );
}

export function Obstacles({ obstacles }) {
  return obstacles.map((o) => {
    const spec = OBSTACLE_SPECS[o.kind] || OBSTACLE_SPECS.box;
    return (
      <RigidBody key={o.id} type="fixed" position={[o.x, 0, -o.y]} rotation={[0, o.yaw || 0, 0]} colliders={false}>
        <CuboidCollider args={[spec.size[0] / 2, PROXY_H / 2, spec.size[2] / 2]} position={[0, PROXY_H / 2, 0]}
          collisionGroups={CG_WORLD} />
        <ObstacleModel kind={o.kind} />
      </RigidBody>
    );
  });
}

// ── Areas with height: buildings, traffic islands, vegetation ────────────────
const BUILDING_H = 0.35;    // m — taller than the LIDAR plane (≈0.28 m), so /scan sees walls

function extruded(poly, height) {
  const shape = new THREE.Shape(poly.map((p) => new THREE.Vector2(p[0], p[1])));
  const g = new THREE.ExtrudeGeometry(shape, { depth: height, bevelEnabled: false });
  g.rotateX(-Math.PI / 2);   // shape (x, y) + extrusion z → (x, height, -y)
  return g;
}

/** Lanelet2 areas that stand up: building walls (with colliders), island curbs, bushes. */
export function AreaStructures({ areas }) {
  const items = useMemo(() => (areas || []).map((a, i) => {
    if (a.subtype === 'building') return { key: `b${i}`, kind: 'building', geo: extruded(a.poly, BUILDING_H) };
    if (a.subtype === 'traffic_island') return { key: `t${i}`, kind: 'island', geo: extruded(a.poly, 0.02) };
    if (a.subtype === 'vegetation') {
      const xs = a.poly.map((p) => p[0]), ys = a.poly.map((p) => p[1]);
      const cx = xs.reduce((s, v) => s + v, 0) / xs.length, cy = ys.reduce((s, v) => s + v, 0) / ys.length;
      const r = Math.min(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys)) / 4;
      const bushes = [[0, 0], [r, r * 0.6], [-r, r * 0.4], [r * 0.5, -r], [-r * 0.7, -r * 0.8]]
        .map(([dx, dy]) => [cx + dx, cy + dy]);
      return { key: `v${i}`, kind: 'vegetation', bushes };
    }
    return null;
  }).filter(Boolean), [areas]);

  return items.map((it) => {
    if (it.kind === 'building') {
      return (
        <RigidBody key={it.key} type="fixed" colliders="trimesh" collisionGroups={CG_WORLD}>
          <mesh geometry={it.geo} castShadow receiveShadow><meshStandardMaterial color="#9ca3af" /></mesh>
        </RigidBody>
      );
    }
    if (it.kind === 'island') {
      return <mesh key={it.key} geometry={it.geo} receiveShadow><meshStandardMaterial color="#b8b0a0" /></mesh>;
    }
    return (
      <group key={it.key}>
        {it.bushes.map(([x, y], k) => (
          <mesh key={k} position={[x, 0.04, -y]} castShadow>
            <sphereGeometry args={[0.05 + (k % 3) * 0.012, 10, 8]} />
            <meshStandardMaterial color={k % 2 ? '#2f6b2a' : '#3f8a36'} />
          </mesh>
        ))}
      </group>
    );
  });
}

// ── NPC cars ─────────────────────────────────────────────────────────────────
const NPC_COLORS = ['#dc2626', '#2563eb', '#f59e0b', '#10b981', '#e5e7eb', '#9333ea'];

export function CarModel({ color }) {
  return (
    <group>
      <mesh position={[0, 0.06, 0]} castShadow><boxGeometry args={[0.40, 0.07, 0.18]} /><meshStandardMaterial color={color} /></mesh>
      <mesh position={[-0.03, 0.115, 0]} castShadow><boxGeometry args={[0.2, 0.05, 0.16]} /><meshStandardMaterial color="#1e293b" /></mesh>
      {[[0.13, 0.085], [0.13, -0.085], [-0.13, 0.085], [-0.13, -0.085]].map(([x, z], i) => (
        <mesh key={i} position={[x, 0.033, z]} rotation={[Math.PI / 2, 0, 0]}>
          <cylinderGeometry args={[0.033, 0.033, 0.02, 14]} /><meshStandardMaterial color="#111" />
        </mesh>
      ))}
    </group>
  );
}

function lanePoseAt(l, s) {
  const c = l.centerline;
  let acc = 0;
  for (let i = 1; i < c.length; i++) {
    const seg = Math.hypot(c[i][0] - c[i - 1][0], c[i][1] - c[i - 1][1]);
    if (acc + seg >= s || i === c.length - 1) {
      const t = seg ? Math.min(1, (s - acc) / seg) : 0;
      return { x: c[i - 1][0] + (c[i][0] - c[i - 1][0]) * t, y: c[i - 1][1] + (c[i][1] - c[i - 1][1]) * t,
        yaw: Math.atan2(c[i][1] - c[i - 1][1], c[i][0] - c[i - 1][0]) };
    }
    acc += seg;
  }
  return { x: c[0][0], y: c[0][1], yaw: 0 };
}

/**
 * Simple rule-based traffic: follow the lane graph at `speed`, pick a random
 * successor at each junction, brake for red/yellow lights and stop signs at the
 * lane's end, and keep a gap behind anything ahead (other NPCs or the QCar).
 */
export function NpcCars({ npcCars, graph, render, project, carRef }) {
  const bodies = useRef([]);
  const byId = useMemo(() => new Map(graph.lanelets.map((l) => [l.id, l])), [graph]);
  const regOf = useMemo(() => {
    // lanelet id → { kind:'light', light } | { kind:'stop' }
    const m = new Map();
    for (const l of render.lights) for (const id of l.lanelets) m.set(id, { kind: 'light', light: l });
    for (const s of render.signs) for (const id of s.lanelets) m.set(id, { kind: 'stop' });
    return m;
  }, [render]);
  const state = useRef(null);
  const q = useMemo(() => new THREE.Quaternion(), []);

  // Place each NPC on the lane nearest to where it was dropped in the editor.
  if (state.current === null || state.current.src !== npcCars || state.current.graph !== graph) {
    state.current = {
      src: npcCars,
      graph,
      cars: npcCars.map((n, i) => {
        let best = null;
        for (const l of graph.lanelets) {
          if (l.kind !== 'lane') continue;
          for (let k = 0; k < l.centerline.length; k++) {
            const p = l.centerline[k];
            const d = Math.hypot(p[0] - n.x, p[1] - n.y);
            if (!best || d < best.d) best = { d, id: l.id, s: (k / Math.max(1, l.centerline.length - 1)) * l.length };
          }
        }
        return best && { lane: best.id, s: best.s, v: 0, speed: n.speed || 0.3, stopTimer: 0, stoppedAt: null, seed: i * 7919 + 13 };
      }),
    };
  }

  useFrame(({ clock }, dt) => {
    dt = Math.min(dt, 0.1);
    const cars = state.current.cars;
    const poses = cars.map((c) => (c ? lanePoseAt(byId.get(c.lane), c.s) : null));
    const qcar = carMapPose(carRef);
    cars.forEach((c, i) => {
      if (!c) return;
      const lane = byId.get(c.lane);
      const pose = poses[i];
      let target = c.speed;
      // Brake for a light / stop sign at the end of this lane.
      const reg = regOf.get(c.lane);
      const toEnd = lane.length - c.s;
      if (reg && toEnd < 0.6) {
        if (reg.kind === 'light') {
          const s = lightState(timingFor(project, reg.light.junction), reg.light.group, clock.elapsedTime);
          if (s !== 'green' && toEnd > 0.05) target = Math.min(target, Math.max(0, (toEnd - 0.08) * 1.5));
        } else if (c.stoppedAt !== c.lane) {
          target = Math.min(target, Math.max(0, (toEnd - 0.08) * 1.5));
          if (c.v < 0.02 && toEnd < 0.15) { c.stopTimer += dt; if (c.stopTimer > 1.0) { c.stoppedAt = c.lane; c.stopTimer = 0; } }
        }
      }
      // Keep a gap behind anything in front (other NPCs + the QCar).
      const fwd = [Math.cos(pose.yaw), Math.sin(pose.yaw)];
      const others = poses.filter((p, j) => p && j !== i);
      if (qcar) others.push(qcar);
      for (const o of others) {
        const dx = o.x - pose.x, dy = o.y - pose.y;
        const ahead = dx * fwd[0] + dy * fwd[1], side = Math.abs(-dx * fwd[1] + dy * fwd[0]);
        if (ahead > 0 && ahead < 0.9 && side < 0.18) target = Math.min(target, Math.max(0, (ahead - 0.5) * 1.5));
      }
      // Smooth accel/brake, then advance (hopping onto a successor at the lane end).
      const a = target > c.v ? 0.5 : 1.5;
      c.v += Math.max(-a * dt, Math.min(a * dt, target - c.v));
      c.s += c.v * dt;
      while (c.s > byId.get(c.lane).length) {
        const cur = byId.get(c.lane);
        if (!cur.next.length) { c.s = cur.length; c.v = 0; break; }
        c.seed = (c.seed * 1103515245 + 12345) % 2147483648;
        c.s -= cur.length;
        // NPCs are cars: only lanes Lanelet2 lets a car use (not bus/bicycle lanes).
        const options = cur.next.filter((id) => byId.get(id)?.forCars !== false);
        const pool = options.length ? options : cur.next;
        c.lane = pool[c.seed % pool.length];
        c.stoppedAt = null;   // next stop sign must be obeyed again (also on later laps)
      }
      const p = lanePoseAt(byId.get(c.lane), c.s);
      const b = bodies.current[i];
      if (b) {
        b.setNextKinematicTranslation({ x: p.x, y: 0, z: -p.y });
        b.setNextKinematicRotation(q.setFromAxisAngle(THREE.Object3D.DEFAULT_UP, p.yaw));
      }
    });
  });

  return npcCars.map((n, i) => {
    const c = state.current.cars[i];
    if (!c) return null;
    const p = lanePoseAt(byId.get(c.lane), c.s);
    return (
      <RigidBody key={n.id} ref={(b) => { bodies.current[i] = b; }} type="kinematicPosition"
        position={[p.x, 0, -p.y]} rotation={[0, p.yaw, 0]} colliders={false}>
        <CuboidCollider args={[0.2, PROXY_H / 2, 0.09]} position={[0, PROXY_H / 2, 0]} collisionGroups={CG_WORLD} />
        <CarModel color={NPC_COLORS[i % NPC_COLORS.length]} />
      </RigidBody>
    );
  });
}
