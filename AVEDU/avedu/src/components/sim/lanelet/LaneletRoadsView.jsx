// =============================================================================
// FILE: src/components/sim/lanelet/LaneletRoadsView.jsx
// Draws the roads of a LAD map from laneletGen's `render` output: asphalt
// between each road's outer bounds, junction patches, and lane paint as flat
// ribbons with a real width (cameras see paint that scales with distance, not
// fixed-pixel lines). Used by BOTH the editor and the simulator.
//
// Frame: render data is in the map frame (x, y); Three.js gets (x, h, -y).
// =============================================================================
import React, { useMemo } from 'react';
import * as THREE from 'three';

const AREA_H = 0.011, ROAD_H = 0.012, WALK_H = 0.0125, PAINT_H = 0.016, STOP_H = 0.017;
const COLORS = { white: '#f2f2f2', yellow: '#f2c200', asphalt: '#2b2b2b', walkway: '#a8a29e' };
// Lanelet2 area subtypes (laneletModel AREA_SUBTYPES). Buildings get walls in
// the simulator (MapActors <Buildings>); here only their footprint.
export const AREA_COLORS = {
  parking: '#333333', freespace: '#303030', vegetation: '#3f7d3a',
  keepout: '#6b1d1d', building: '#6b7280', traffic_island: '#b8b0a0',
};
const DASH = 0.18, GAP = 0.14;

const sub = (a, b) => [a[0] - b[0], a[1] - b[1]];
const len = (v) => Math.hypot(v[0], v[1]);

function stripGeometry(left, right, h) {
  // Triangle strip between two equally-sampled polylines.
  const pos = [], idx = [];
  for (let i = 0; i < left.length; i++) {
    pos.push(left[i][0], h, -left[i][1], right[i][0], h, -right[i][1]);
    if (i > 0) {
      const a = 2 * (i - 1), b = a + 1, c = a + 2, d = a + 3;
      idx.push(a, b, c, b, d, c);
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setIndex(idx);
  g.computeVertexNormals();
  return g;
}

function ribbon(poly, width) {
  const half = width / 2, left = [], right = [];
  for (let i = 0; i < poly.length; i++) {
    const a = poly[Math.max(0, i - 1)], b = poly[Math.min(poly.length - 1, i + 1)];
    const t = sub(b, a), l = len(t) || 1, n = [-t[1] / l, t[0] / l];
    left.push([poly[i][0] + n[0] * half, poly[i][1] + n[1] * half]);
    right.push([poly[i][0] - n[0] * half, poly[i][1] - n[1] * half]);
  }
  return [left, right];
}

function dashes(poly) {
  // Split a polyline into DASH-long pieces separated by GAP.
  const out = [];
  let cur = [poly[0]], s = 0, on = true;
  for (let i = 1; i < poly.length; i++) {
    let a = poly[i - 1];
    const b = poly[i];
    let segLen = len(sub(b, a));
    while (segLen > 0) {
      const room = (on ? DASH : GAP) - s;
      if (segLen < room) { s += segLen; if (on) cur.push(b); segLen = 0; }
      else {
        const t = room / segLen, p = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        if (on) { cur.push(p); if (cur.length > 1) out.push(cur); } else { cur = [p]; }
        on = !on; s = 0; a = p; segLen = len(sub(b, a));
      }
    }
  }
  if (on && cur.length > 1) out.push(cur);
  return out;
}

function mergeStrips(pairs, h) {
  // One BufferGeometry for many strips → one draw call per colour.
  const geoms = pairs.filter(([l]) => l.length > 1).map(([l, r]) => stripGeometry(l, r, h));
  if (!geoms.length) return null;
  const pos = [], idx = [];
  let base = 0;
  for (const g of geoms) {
    const p = g.getAttribute('position').array;
    for (const v of p) pos.push(v);
    for (const i of g.getIndex().array) idx.push(i + base);
    base += p.length / 3;
    g.dispose();
  }
  const out = new THREE.BufferGeometry();
  out.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  out.setIndex(idx);
  out.computeVertexNormals();
  return out;
}

export default function LaneletRoadsView({ render, highlightRoad = null }) {
  const geo = useMemo(() => {
    if (!render) return null;
    const asphalt = mergeStrips(render.roads.map((r) => [r.left, r.right]), ROAD_H);
    const flatPoly = (poly, h) => {
      const g = new THREE.ShapeGeometry(new THREE.Shape(poly.map((p) => new THREE.Vector2(p[0], p[1]))));
      g.rotateX(-Math.PI / 2);   // shape (x, y) → (x, 0, -y)
      g.translate(0, h, 0);
      return g;
    };
    const junctions = render.junctions.map((j) => flatPoly(j.poly, ROAD_H + 0.0005));
    const areas = (render.areas || []).map((a) => ({ subtype: a.subtype, geo: flatPoly(a.poly, AREA_H) }));
    const parkingOutlines = (render.areas || []).filter((a) => a.subtype === 'parking')
      .map((a) => ribbon([...a.poly, a.poly[0]], 0.015));
    const walkways = mergeStrips((render.walkways || []).map((w) => [w.left, w.right]), WALK_H);
    const zebra = (render.crosswalks || []).flatMap((c) => c.bars.map((b) => flatPoly(b, PAINT_H + 0.0005)));
    const byColor = { white: [], yellow: [] };
    for (const p of render.paint) {
      const pieces = p.dashed ? dashes(p.pts) : [p.pts];
      for (const piece of pieces) byColor[p.color]?.push(ribbon(piece, p.width));
    }
    const stops = render.stopLines.map((s) => ribbon(s.pts, 0.04));
    return {
      asphalt,
      junctions,
      areas,
      walkways,
      zebra,
      parkingLines: mergeStrips(parkingOutlines, PAINT_H),
      white: mergeStrips(byColor.white, PAINT_H),
      yellow: mergeStrips(byColor.yellow, PAINT_H),
      stops: mergeStrips(stops, STOP_H),
      highlight: highlightRoad
        ? mergeStrips(render.roads.filter((r) => r.road === highlightRoad).map((r) => [r.left, r.right]), ROAD_H + 0.002)
        : null,
    };
  }, [render, highlightRoad]);

  if (!geo) return null;
  const mat = (color, extra = {}) => (
    <meshStandardMaterial color={color} roughness={0.9} side={THREE.DoubleSide}
      polygonOffset polygonOffsetFactor={-2} {...extra} />
  );
  return (
    <group>
      {geo.areas.map((a, i) => (
        <mesh key={`a${i}`} geometry={a.geo} receiveShadow>{mat(AREA_COLORS[a.subtype] || '#303030')}</mesh>
      ))}
      {geo.parkingLines && <mesh geometry={geo.parkingLines} receiveShadow>{mat(COLORS.white, { polygonOffsetFactor: -4 })}</mesh>}
      {geo.walkways && <mesh geometry={geo.walkways} receiveShadow>{mat(COLORS.walkway)}</mesh>}
      {geo.asphalt && <mesh geometry={geo.asphalt} receiveShadow>{mat(COLORS.asphalt)}</mesh>}
      {geo.zebra.map((g, i) => <mesh key={`z${i}`} geometry={g} receiveShadow>{mat(COLORS.white, { polygonOffsetFactor: -6 })}</mesh>)}
      {geo.junctions.map((g, i) => <mesh key={i} geometry={g} receiveShadow>{mat(COLORS.asphalt)}</mesh>)}
      {geo.white && <mesh geometry={geo.white} receiveShadow>{mat(COLORS.white, { polygonOffsetFactor: -4 })}</mesh>}
      {geo.yellow && <mesh geometry={geo.yellow} receiveShadow>{mat(COLORS.yellow, { polygonOffsetFactor: -4 })}</mesh>}
      {geo.stops && <mesh geometry={geo.stops} receiveShadow>{mat(COLORS.white, { polygonOffsetFactor: -5 })}</mesh>}
      {geo.highlight && (
        <mesh geometry={geo.highlight}>
          <meshBasicMaterial color="#22d3ee" transparent opacity={0.25} depthWrite={false} side={THREE.DoubleSide} />
        </mesh>
      )}
    </group>
  );
}
