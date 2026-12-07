// src/components/sim/GoalPicker.jsx
//
// "Set goal" mode: while `active`, clicking the ground publishes
// geometry_msgs/PoseStamped on <ns>/goal_pose (frame "map"), which the Lanelet2
// map server routes to (and a Nav2 goal bridge can consume later).
//
// No orientation is sent (all-zero quaternion) — the map server then snaps to
// the nearest lane, so click on the side of the road you want to arrive on.
// Frame: sim (x, z) → map (x, y = -z).
// Must live inside <Canvas> and under <ROSProvider> (ROSContext).

import { useContext, useEffect, useRef, useState } from 'react';
import { ROSContext } from './ROSContext';
import DebugLayer from './DebugLayer';
import { GROUND_Y } from '../simulator/QCarBody';

export default function GoalPicker({ namespace = '', active = false }) {
  const { advertise, connected } = useContext(ROSContext);
  const topicRef = useRef(null);
  const [goal, setGoal] = useState(null);   // last picked [x, z] in sim coords
  const topicName = namespace ? `${namespace}/goal_pose` : '/goal_pose';

  useEffect(() => {
    if (!connected || !advertise) return undefined;
    const t = advertise(topicName, 'geometry_msgs/PoseStamped', { queue_size: 1 });
    topicRef.current = t;
    return () => {
      t.unadvertise();
      topicRef.current = null;
    };
  }, [connected, advertise, topicName]);

  const onClick = (e) => {
    // Ignore the click that ends an orbit-drag.
    if (e.delta > 5 || !topicRef.current) return;
    e.stopPropagation();
    const { x, z } = e.point;
    const now = Date.now();
    topicRef.current.publish({
      header: { stamp: { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1e6 }, frame_id: 'map' },
      pose: { position: { x, y: -z, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 0 } },
    });
    setGoal([x, z]);
  };

  return (
    <>
      {active && (
        // Invisible catch-plane — only mounted in goal mode so it never
        // swallows clicks otherwise.
        <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, GROUND_Y + 0.02, 0]} onClick={onClick}>
          <planeGeometry args={[100, 100]} />
          <meshBasicMaterial transparent opacity={0} depthWrite={false} />
        </mesh>
      )}
      {goal && (
        <DebugLayer>
          <mesh position={[goal[0], GROUND_Y + 0.12, goal[1]]}>
            <coneGeometry args={[0.07, 0.2, 16]} />
            <meshStandardMaterial color="#a855f7" emissive="#7e22ce" emissiveIntensity={0.6} />
          </mesh>
        </DebugLayer>
      )}
    </>
  );
}
