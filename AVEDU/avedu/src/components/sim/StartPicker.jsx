// src/components/sim/StartPicker.jsx
//
// "Set start" mode (like RViz's 2D Pose Estimate): while `active`, press on the
// ground where the car should be and drag towards where it should face, then
// release. onPick({ x, z, yaw }) moves the sim car there (MapRunner rebuilds the
// physics world with that start), and the pose is published on <ns>/initialpose
// so the QCar Odometry estimate starts there too — on a QCar canvas, that tells
// the real car's odometry where the real car is.
// A click without a drag keeps the previous heading.
//
// Frames: sim (x, z) → map (x, y = −z); yaw about +Y, forward = (cos yaw, 0, −sin yaw).
// Must live inside <Canvas> and under <ROSProvider>. MapRunner disables
// OrbitControls while this is active so the drag doesn't orbit the camera.

import { useContext, useEffect, useRef, useState } from 'react';
import { ROSContext } from './ROSContext';
import DebugLayer from './DebugLayer';
import { GROUND_Y } from '../simulator/QCarBody';

const MIN_DRAG = 0.05;   // m — shorter drags keep the previous heading

function Arrow({ x, z, yaw }) {
  return (
    <group position={[x, GROUND_Y + 0.08, z]} rotation={[0, yaw, 0]}>
      <mesh position={[0.18, 0, 0]}>
        <boxGeometry args={[0.36, 0.02, 0.03]} />
        <meshBasicMaterial color="#22c55e" />
      </mesh>
      <mesh position={[0.4, 0, 0]} rotation={[0, 0, -Math.PI / 2]}>
        <coneGeometry args={[0.06, 0.12, 12]} />
        <meshBasicMaterial color="#22c55e" />
      </mesh>
    </group>
  );
}

export default function StartPicker({ namespace = '', active = false, defaultYaw = 0, onPick }) {
  const { advertise, connected } = useContext(ROSContext);
  const topicRef = useRef(null);
  const [drag, setDrag] = useState(null);   // { x, z, yaw } while the button is down
  const topicName = namespace ? `${namespace}/initialpose` : '/initialpose';

  useEffect(() => {
    if (!connected || !advertise) return undefined;
    const t = advertise(topicName, 'geometry_msgs/PoseWithCovarianceStamped', { queue_size: 1 });
    topicRef.current = t;
    return () => {
      t.unadvertise();
      topicRef.current = null;
    };
  }, [connected, advertise, topicName]);

  useEffect(() => { if (!active) setDrag(null); }, [active]);

  const headingTo = (d, p) => {
    const dx = p.x - d.x;
    const dz = p.z - d.z;
    return Math.hypot(dx, dz) < MIN_DRAG ? defaultYaw : Math.atan2(-dz, dx);
  };

  const onDown = (e) => {
    e.stopPropagation();
    e.target.setPointerCapture?.(e.pointerId);
    setDrag({ x: e.point.x, z: e.point.z, yaw: defaultYaw });
  };
  const onMove = (e) => {
    if (!drag) return;
    e.stopPropagation();
    setDrag((d) => d && { ...d, yaw: headingTo(d, e.point) });
  };
  const onUp = (e) => {
    if (!drag) return;
    e.stopPropagation();
    e.target.releasePointerCapture?.(e.pointerId);
    const pose = { x: drag.x, z: drag.z, yaw: headingTo(drag, e.point) };
    setDrag(null);
    const now = Date.now();
    topicRef.current?.publish({
      header: { stamp: { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1e6 }, frame_id: 'map' },
      pose: {
        pose: {
          position: { x: pose.x, y: -pose.z, z: 0 },
          orientation: { x: 0, y: 0, z: Math.sin(pose.yaw / 2), w: Math.cos(pose.yaw / 2) },
        },
        covariance: new Array(36).fill(0),
      },
    });
    onPick?.(pose);
  };

  if (!active) return null;
  return (
    <>
      {/* Invisible catch-plane — only mounted while picking. */}
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, GROUND_Y + 0.02, 0]}
        onPointerDown={onDown} onPointerMove={onMove} onPointerUp={onUp}>
        <planeGeometry args={[100, 100]} />
        <meshBasicMaterial transparent opacity={0} depthWrite={false} />
      </mesh>
      {drag && <DebugLayer><Arrow {...drag} /></DebugLayer>}
    </>
  );
}
