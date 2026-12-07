// src/components/sim/LaneletMapViz.jsx
//
// Draws the Lanelet2 map the map server (lad_maps/lanelet2_map_server) has
// open: subscribes to <ns>/lanelet_map/markers (visualization_msgs/MarkerArray,
// latched) and renders its LINE_LIST markers — lane bounds, centerlines and
// direction chevrons — so students see exactly the lanes the router uses.
//
// Frame: map == odom (x = sim_x, y = -sim_z) → sim (x, y_up, z = -y).
// Rendered on the DebugLayer so the car cameras never see it.
// Must live inside <Canvas> and under <ROSProvider> (ROSContext).

import { useContext, useEffect, useState } from 'react';
import { Line } from '@react-three/drei';
import { ROSContext } from './ROSContext';
import DebugLayer from './DebugLayer';
import { GROUND_Y } from '../simulator/QCarBody';

const LINE_LIST = 5;
const DELETEALL = 3;
const LIFT = { bounds: 0.03, centerlines: 0.032, direction: 0.034 };
const WIDTH = { bounds: 1.6, centerlines: 1, direction: 1.6 };

const toHex = (c) => '#' + [c?.r ?? 1, c?.g ?? 1, c?.b ?? 1]
  .map((v) => Math.round(Math.min(1, Math.max(0, v)) * 255).toString(16).padStart(2, '0'))
  .join('');

export default function LaneletMapViz({ namespace = '' }) {
  const { subscribeTopic, connected } = useContext(ROSContext);
  const [layers, setLayers] = useState([]);
  const topicName = namespace ? `${namespace}/lanelet_map/markers` : '/lanelet_map/markers';

  useEffect(() => {
    if (!connected || !subscribeTopic) return undefined;
    const unsub = subscribeTopic(topicName, 'visualization_msgs/MarkerArray', (msg) => {
      const next = [];
      for (const m of msg?.markers || []) {
        if (m.action === DELETEALL || m.type !== LINE_LIST || !m.points?.length) continue;
        const y = GROUND_Y + (LIFT[m.ns] ?? 0.03);
        next.push({
          key: `${m.ns}/${m.id}`,
          color: toHex(m.color),
          opacity: m.color?.a ?? 1,
          width: WIDTH[m.ns] ?? 1.2,
          points: m.points.map((p) => [p.x, y, -p.y]),
        });
      }
      setLayers(next);
    });
    return unsub;
  }, [connected, subscribeTopic, topicName]);

  if (!layers.length) return null;
  return (
    <DebugLayer>
      {layers.map((l) => (
        <Line key={l.key} points={l.points} segments color={l.color}
          lineWidth={l.width} transparent opacity={l.opacity} />
      ))}
    </DebugLayer>
  );
}
