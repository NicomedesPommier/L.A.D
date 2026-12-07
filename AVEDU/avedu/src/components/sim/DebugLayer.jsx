// src/components/sim/DebugLayer.jsx
//
// Wrap overlays — planned path, lanelet map, goal markers — so the main view
// shows them but the car's sensor cameras do NOT: they must never leak into
// the published camera images and fool perception nodes (e.g. lanelet
// boundary lines drawn on top of the real lane paint).
//
// Every DebugLayer group registers itself here; FrontCamera hides all of them
// for the duration of its own off-screen render (hideDebugOverlays). Hiding the
// group covers whatever its children render, even after they re-create their
// objects — unlike per-object layer tags, which go stale.

import { useLayoutEffect, useRef } from 'react';

const groups = new Set();

/** Hide every debug overlay; returns a function that restores them. */
export function hideDebugOverlays() {
  const hidden = [];
  for (const g of groups) {
    if (g.visible) {
      g.visible = false;
      hidden.push(g);
    }
  }
  return () => hidden.forEach((g) => { g.visible = true; });
}

export default function DebugLayer({ children }) {
  const group = useRef(null);

  useLayoutEffect(() => {
    const g = group.current;
    groups.add(g);
    return () => groups.delete(g);
  }, []);

  return <group ref={group}>{children}</group>;
}
