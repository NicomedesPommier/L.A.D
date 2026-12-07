// src/components/sim/OdomEstimate.jsx
//
// The odometry estimate next to the sim car, so drift is visible:
//   * subscribes <ns>/odom_est (QCar Odometry block: encoder + gyro dead reckoning;
//     on a QCar canvas, the real car's own odometry)
//   * draws it as an orange ghost car, with a trail for it and one for the sim car
//   * writes the gap between the two into driftRef (shown by the Odometry widget)
//   * followEstimate: relays the estimate onto <ns>/odom, so the stack (Route
//     Tracker, Speed Controller, map server, Nav2 bridge) follows the estimate
//     instead of the sim car — QCarBody / OdomPathPublisher stop publishing /odom.
//
// Frames (OdomPathPublisher convention): map x = sim x, map y = −sim z, yaw about +Y.
// Must live inside <Canvas> and under <RosBridgeProvider>. Overlays are in a
// DebugLayer, so the car's cameras never see them.

import React, { useEffect, useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import * as THREE from 'three';
import ROSLIB from 'roslib';
import { useRos } from '../../hooks/useRosBridge';
import DebugLayer from './DebugLayer';

const TRAIL_MAX = 4000;     // points per trail
const TRAIL_STEP = 0.02;    // m between trail points
const TRAIL_Y = 0.012;      // just above the road
const EST_COLOR = '#f97316';
const CAR_COLOR = '#22d3ee';

function useTrail(color) {
  return useMemo(() => {
    const positions = new Float32Array(TRAIL_MAX * 3);
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geometry.setDrawRange(0, 0);
    const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color }));
    line.frustumCulled = false;
    let n = 0;
    let last = null;
    return {
      line,
      push(x, z) {
        if (last && Math.hypot(x - last[0], z - last[1]) < TRAIL_STEP) return;
        if (n >= TRAIL_MAX) {            // full: drop the oldest half
          positions.copyWithin(0, (TRAIL_MAX / 2) * 3);
          n = TRAIL_MAX / 2;
        }
        positions.set([x, TRAIL_Y, z], n * 3);
        n += 1;
        last = [x, z];
        geometry.setDrawRange(0, n);
        geometry.attributes.position.needsUpdate = true;
      },
      clear() {
        n = 0;
        last = null;
        geometry.setDrawRange(0, 0);
      },
    };
  }, [color]);
}

export default function OdomEstimate({ carRef, namespace = '', followEstimate = false, driftRef }) {
  const { ros, connected } = useRos();
  const est = useRef(null);          // { x, y, yaw, t } from the last /odom_est
  const relay = useRef(null);
  const ghost = useRef(null);
  const carTrail = useTrail(CAR_COLOR);
  const estTrail = useTrail(EST_COLOR);
  const travelled = useRef({ d: 0, last: null });
  const clearSeen = useRef(0);

  // Relay the estimate onto /odom while the stack should follow it.
  useEffect(() => {
    if (!followEstimate || !connected || !ros.current) return undefined;
    const t = new ROSLIB.Topic({ ros: ros.current, name: `${namespace}/odom`, messageType: 'nav_msgs/Odometry', queue_size: 1 });
    t.advertise();
    relay.current = t;
    return () => {
      try { t.unadvertise(); } catch {}
      relay.current = null;
    };
  }, [followEstimate, connected, ros, namespace]);

  useEffect(() => {
    if (!connected || !ros.current) return undefined;
    const t = new ROSLIB.Topic({ ros: ros.current, name: `${namespace}/odom_est`, messageType: 'nav_msgs/Odometry', queue_size: 1 });
    const cb = (msg) => {
      const p = msg.pose.pose.position;
      const q = msg.pose.pose.orientation;
      est.current = { x: p.x, y: p.y, yaw: 2 * Math.atan2(q.z, q.w), t: performance.now() };
      if (relay.current) relay.current.publish(new ROSLIB.Message(msg));
    };
    t.subscribe(cb);
    return () => {
      try { t.unsubscribe(cb); } catch {}
      est.current = null;
    };
  }, [connected, ros, namespace]);

  useFrame(() => {
    const drift = driftRef?.current;
    if (drift && drift.clearTrails !== clearSeen.current) {
      clearSeen.current = drift.clearTrails;
      carTrail.clear();
      estTrail.clear();
      travelled.current = { d: 0, last: null };
    }

    let car = null;
    try {
      const tr = carRef?.current?.translation();
      const r = carRef?.current?.rotation();
      if (tr && r) car = { x: tr.x, y: -tr.z, yaw: 2 * Math.atan2(r.y, r.w) };
    } catch {}
    if (car) {
      carTrail.push(car.x, -car.y);
      const tv = travelled.current;
      if (tv.last) tv.d += Math.hypot(car.x - tv.last.x, car.y - tv.last.y);
      tv.last = car;
    }

    const e = est.current;
    if (ghost.current) ghost.current.visible = Boolean(e);
    if (!e) {
      if (drift) Object.assign(drift, { hasEstimate: false });
      return;
    }
    estTrail.push(e.x, -e.y);
    if (ghost.current) {
      ghost.current.position.set(e.x, 0, -e.y);
      ghost.current.rotation.set(0, e.yaw, 0);
    }
    if (drift && car) {
      const dyaw = Math.atan2(Math.sin(e.yaw - car.yaw), Math.cos(e.yaw - car.yaw));
      Object.assign(drift, {
        hasEstimate: true,
        ageS: (performance.now() - e.t) / 1000,
        dist: Math.hypot(e.x - car.x, e.y - car.y),
        dyawDeg: (dyaw * 180) / Math.PI,
        travelled: travelled.current.d,
      });
    }
  });

  return (
    <DebugLayer>
      <primitive object={carTrail.line} />
      <primitive object={estTrail.line} />
      <group ref={ghost} visible={false}>
        {/* QCar-sized ghost, nose along +x (forward = (cos yaw, 0, −sin yaw)) */}
        <mesh position={[0, 0.07, 0]}>
          <boxGeometry args={[0.42, 0.1, 0.19]} />
          <meshBasicMaterial color={EST_COLOR} transparent opacity={0.45} depthWrite={false} />
        </mesh>
        <mesh position={[0.26, 0.07, 0]} rotation={[0, 0, -Math.PI / 2]}>
          <coneGeometry args={[0.05, 0.1, 12]} />
          <meshBasicMaterial color={EST_COLOR} />
        </mesh>
      </group>
    </DebugLayer>
  );
}
