// =============================================================================
// FILE: src/components/rosgraph/RosGraphView.jsx
// ROS graph view (rqt_graph-style): ROS nodes (rounded boxes) → topics
// (rectangles) → nodes, read through rosapi. Loads once when ROS connects and
// then only on ↻ Refresh — one refresh is 1 + N_nodes + 1 rosapi calls, too
// many to repeat every few seconds on the shared container.
// Used by the canvas "ROS Graph" block (blocks/RosGraphNode.jsx).
//
//   <RosGraphView getRos={() => rosInstance} connected namespace="/ws_<id>" />
//
// Wheel = zoom · drag = pan · hover = highlight connections · click = details.
// The `nodrag nowheel nopan` classes keep the canvas (ReactFlow) from stealing
// those gestures when this lives inside a block.
// =============================================================================
import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { buildGraph, fetchRosGraph, graphSignature, layoutGraph, shortLabel } from './rosGraphModel';

const COLORS = {
  node:  { fill: '#0f2a44', stroke: '#38bdf8', text: '#e0f2fe' },
  sim:   { fill: '#0f3a2a', stroke: '#34d399', text: '#d1fae5' },
  topic: { fill: '#1f2937', stroke: '#64748b', text: '#cbd5e1' },
};

export default function RosGraphView({ getRos, connected, namespace = '', height = '100%', compact = false }) {
  const [raw, setRaw] = useState(null);
  const [error, setError] = useState(null);
  const [scope, setScope] = useState('workspace');
  const [showSim, setShowSim] = useState(true);
  const [showLeaves, setShowLeaves] = useState(false);
  const [loading, setLoading] = useState(false);
  const [updatedAt, setUpdatedAt] = useState(null);
  const [hover, setHover] = useState(null);
  const [selected, setSelected] = useState(null);
  const [view, setView] = useState({ k: 1, tx: 0, ty: 0 });
  const [size, setSize] = useState({ w: 400, h: 300 });
  const wrap = useRef(null);
  const drag = useRef(null);
  const busy = useRef(false);
  const fittedFor = useRef(null);

  // ── data ─────────────────────────────────────────────────────────────────
  const refresh = useCallback(async () => {
    const ros = getRos?.();
    if (!ros || !connected || busy.current) return;
    busy.current = true;
    setLoading(true);
    try {
      setRaw(await fetchRosGraph(ros));
      setUpdatedAt(new Date());
      setError(null);
    } catch (e) {
      setError(e?.message === 'timeout' ? 'rosapi did not answer — is ENABLE_ROSAPI=1?' : (e?.message || String(e)));
    } finally {
      busy.current = false;
      setLoading(false);
    }
  }, [getRos, connected]);
  // Load once when ROS (re)connects; after that only the ↻ button refreshes.
  useEffect(() => { refresh(); }, [refresh]);

  const graph = useMemo(() => (raw ? buildGraph(raw, { namespace, scope, showSim, hideLeaves: !showLeaves }) : null),
    [raw, namespace, scope, showSim, showLeaves]);
  const sig = graph ? graphSignature(graph) : '';
  // Wide panel → left-to-right, tall panel → top-to-bottom (the pipeline is long).
  const dir = size.w >= size.h * 1.2 ? 'LR' : 'TB';
  // Re-layout only when the structure (or orientation) changes, so the picture doesn't jump.
  // eslint-disable-next-line react-hooks/exhaustive-deps
  const lay = useMemo(() => (graph ? layoutGraph(graph, dir) : null), [sig, dir]);

  // ── size + fit ────────────────────────────────────────────────────────────
  useEffect(() => {
    const el = wrap.current;
    if (!el) return undefined;
    const ro = new ResizeObserver(([e]) => setSize({ w: e.contentRect.width, h: e.contentRect.height }));
    ro.observe(el);
    return () => ro.disconnect();
  }, []);
  const fit = useCallback(() => {
    if (!lay) return;
    const k = Math.min(1.4, Math.max(0.2, Math.min(size.w / lay.width, size.h / lay.height)));
    setView({ k, tx: (size.w - lay.width * k) / 2, ty: (size.h - lay.height * k) / 2 });
  }, [lay, size]);
  useEffect(() => {
    // Fit once per new layout (and when the panel is resized from tiny).
    const key = `${sig}|${scope}|${showSim}|${showLeaves}|${dir}`;
    if (lay && fittedFor.current !== key) { fittedFor.current = key; fit(); }
  }, [lay, sig, scope, showSim, showLeaves, dir, fit]);

  // ── pan / zoom ────────────────────────────────────────────────────────────
  const onWheel = (e) => {
    e.stopPropagation();
    const r = wrap.current.getBoundingClientRect();
    const mx = e.clientX - r.left, my = e.clientY - r.top;
    setView((v) => {
      const k = Math.min(3, Math.max(0.15, v.k * (e.deltaY < 0 ? 1.12 : 1 / 1.12)));
      return { k, tx: mx - ((mx - v.tx) * k) / v.k, ty: my - ((my - v.ty) * k) / v.k };
    });
  };
  const onDown = (e) => { drag.current = { x: e.clientX, y: e.clientY, v: view, moved: false }; };
  const onMove = (e) => {
    const d = drag.current;
    if (!d) return;
    if (Math.abs(e.clientX - d.x) + Math.abs(e.clientY - d.y) > 3) d.moved = true;
    setView({ ...d.v, tx: d.v.tx + e.clientX - d.x, ty: d.v.ty + e.clientY - d.y });
  };
  const onUp = () => {
    if (drag.current && !drag.current.moved) setSelected(null);   // click on empty space
    drag.current = null;
  };

  // ── render ────────────────────────────────────────────────────────────────
  const touches = (e) => hover && (e.from === hover || e.to === hover);
  const vmap = useMemo(() => new Map((graph?.vertices || []).map((v) => [v.id, v])), [graph]);
  const sel = selected && vmap.get(selected);
  const maxY = lay ? Math.max(0, ...[...lay.boxes.values()].map((b) => b.y + b.h)) : 0;
  const maxX = lay ? Math.max(0, ...[...lay.boxes.values()].map((b) => b.x + b.w)) : 0;

  let status = null;
  if (!connected) status = 'ROS disconnected';
  else if (error) status = error;
  else if (!raw) status = 'Reading the ROS graph…';
  else if (!graph.vertices.length) status = scope === 'workspace'
    ? 'No nodes on this workspace yet — run some nodes (or switch to "all").'
    : 'No nodes found.';

  return (
    <div style={{ display: 'flex', flexDirection: 'column', height, background: '#080f1a', color: '#cbd5e1', fontSize: 11 }}>
      <div style={S.bar}>
        <select className="nodrag" value={scope} onChange={(e) => setScope(e.target.value)} style={S.sel}
          title="workspace = only this canvas's topics (/ws_…); all = every node in the container">
          <option value="workspace">this workspace</option>
          <option value="all">all</option>
        </select>
        {!compact && (
          <>
            <label style={S.chk}><input type="checkbox" checked={showSim} onChange={(e) => setShowSim(e.target.checked)} /> simulator</label>
            <label style={S.chk} title="Show topics nobody publishes or nobody subscribes (hidden by default, like rqt_graph)">
              <input type="checkbox" checked={showLeaves} onChange={(e) => setShowLeaves(e.target.checked)} /> leaf topics</label>
          </>
        )}
        <button className="nodrag" style={S.btn} onClick={refresh} disabled={loading || !connected}
          title="Read the ROS graph again (start/stop nodes, then press this)">
          {loading ? '…' : '↻ Refresh'}
        </button>
        <button className="nodrag" style={S.btn} onClick={fit} title="Fit to view">⤢</button>
        <span style={{ marginLeft: 'auto', opacity: 0.55 }}>
          {graph ? `${graph.vertices.filter((v) => v.kind !== 'topic').length} nodes · ${graph.vertices.filter((v) => v.kind === 'topic').length} topics` : ''}
          {updatedAt ? ` · ${updatedAt.toLocaleTimeString()}` : ''}
        </span>
      </div>

      <div ref={wrap} className="nodrag nowheel nopan" style={{ flex: 1, position: 'relative', overflow: 'hidden', cursor: drag.current ? 'grabbing' : 'grab' }}
        onWheel={onWheel} onPointerDown={onDown} onPointerMove={onMove} onPointerUp={onUp} onPointerLeave={() => { drag.current = null; }}>
        {status && <div style={S.status}>{status}</div>}
        {lay && graph && (
          <svg width="100%" height="100%" style={{ display: 'block' }}>
            <defs>
              {['#475569', '#38bdf8', '#f59e0b'].map((c) => (
                <marker key={c} id={`arr${c.slice(1)}`} viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">
                  <path d="M0,0 L10,5 L0,10 z" fill={c} />
                </marker>
              ))}
            </defs>
            <g transform={`translate(${view.tx},${view.ty}) scale(${view.k})`}>
              {graph.edges.map((e, i) => {
                const a = lay.boxes.get(e.from), b = lay.boxes.get(e.to);
                if (!a || !b) return null;
                const isBack = lay.back.has(i);
                let d;
                if (lay.dir === 'TB') {
                  // forward: bottom → top of the next row; back edges loop around the right side
                  d = isBack
                    ? `M${a.x + a.w},${a.y + a.h / 2} C${maxX + 50},${a.y} ${maxX + 50},${b.y + b.h} ${b.x + b.w},${b.y + b.h / 2}`
                    : `M${a.x + a.w / 2},${a.y + a.h} C${a.x + a.w / 2},${a.y + a.h + 26} ${b.x + b.w / 2},${b.y - 26} ${b.x + b.w / 2},${b.y}`;
                } else {
                  // forward: right side → left side of the next column; back edges loop underneath
                  const sx = a.x + a.w, sy = a.y + a.h / 2, ex = b.x, ey = b.y + b.h / 2;
                  d = isBack
                    ? `M${sx},${sy} C${sx + 60},${maxY + 45} ${ex - 60},${maxY + 45} ${ex},${ey}`
                    : `M${sx},${sy} C${sx + 40},${sy} ${ex - 40},${ey} ${ex},${ey}`;
                }
                const hot = touches(e), color = hot ? '#38bdf8' : isBack ? '#f59e0b' : '#475569';
                return (
                  <path key={i} d={d} fill="none" stroke={color} strokeWidth={hot ? 2.2 : 1.3}
                    strokeDasharray={isBack ? '5 4' : undefined} opacity={hover && !hot ? 0.25 : 0.95}
                    markerEnd={`url(#arr${color.slice(1)})`} />
                );
              })}
              {graph.vertices.map((v) => {
                const b = lay.boxes.get(v.id);
                if (!b) return null;
                const c = COLORS[v.kind];
                const lit = hover === v.id || selected === v.id
                  || (hover && graph.edges.some((e) => (e.from === hover && e.to === v.id) || (e.to === hover && e.from === v.id)));
                return (
                  <g key={v.id} transform={`translate(${b.x},${b.y})`} style={{ cursor: 'pointer' }}
                    opacity={hover && !lit ? 0.4 : 1}
                    onPointerEnter={() => setHover(v.id)} onPointerLeave={() => setHover(null)}
                    onPointerDown={(ev) => ev.stopPropagation()}
                    onClick={(ev) => { ev.stopPropagation(); setSelected(v.id); }}>
                    <title>{v.full || v.label}{v.type ? `
${v.type}` : ''}</title>
                    <rect width={b.w} height={b.h} rx={v.kind === 'topic' ? 3 : 14}
                      fill={c.fill} stroke={selected === v.id ? '#facc15' : c.stroke} strokeWidth={selected === v.id ? 2 : 1.2} />
                    <text x={b.w / 2} y={b.h / 2 + 4} textAnchor="middle" fill={c.text}
                      fontSize={11} fontFamily={v.kind === 'topic' ? 'monospace' : 'inherit'}>
                      {shortLabel(v.label)}
                    </text>
                  </g>
                );
              })}
            </g>
          </svg>
        )}
        {sel && (
          <div style={S.details} onPointerDown={(e) => e.stopPropagation()}>
            <div style={{ fontWeight: 700, color: COLORS[sel.kind].stroke }}>
              {sel.kind === 'topic' ? '📨 topic' : sel.kind === 'sim' ? '🌐 simulator' : '⚙ node'} {sel.full}
            </div>
            {sel.type && <div>type: <code>{sel.type}</code></div>}
            {sel.kind === 'topic' ? (
              <>
                <div>published by: {sel.pubs.join(', ') || '— nobody (nothing arrives!)'}</div>
                <div>subscribed by: {sel.subs.join(', ') || '— nobody (nobody listens)'}</div>
              </>
            ) : (
              <>
                <div>publishes: {sel.pubs.map((t) => vmap.get(`t:${t}`)?.label || t).join(', ') || '—'}</div>
                <div>subscribes: {sel.subs.map((t) => vmap.get(`t:${t}`)?.label || t).join(', ') || '—'}</div>
              </>
            )}
          </div>
        )}
        {!compact && lay && (
          <div style={S.legend}>
            <span style={{ color: COLORS.node.stroke }}>▢ node</span>
            <span style={{ color: COLORS.topic.stroke }}>▭ topic</span>
            <span style={{ color: '#f59e0b' }}>⤺ feedback loop</span>
          </div>
        )}
      </div>
    </div>
  );
}

const S = {
  bar: { display: 'flex', alignItems: 'center', gap: 6, padding: '5px 8px', borderBottom: '1px solid #1c2e3e', flexShrink: 0 },
  sel: { background: '#0d2035', color: '#cfe', border: '1px solid #1c3a52', borderRadius: 4, fontSize: 11, padding: '2px 4px' },
  btn: { background: 'none', color: '#7df9ff', border: '1px solid #1c3a52', borderRadius: 4, cursor: 'pointer', fontSize: 11, padding: '1px 7px' },
  chk: { display: 'flex', alignItems: 'center', gap: 3, fontSize: 11, opacity: 0.8 },
  status: { position: 'absolute', inset: 0, display: 'flex', alignItems: 'center', justifyContent: 'center', opacity: 0.6, padding: 16, textAlign: 'center' },
  details: { position: 'absolute', left: 8, right: 8, bottom: 8, background: 'rgba(8,20,34,0.94)', border: '1px solid #1c3a52', borderRadius: 6, padding: '6px 8px', lineHeight: 1.6, cursor: 'default', wordBreak: 'break-word' },
  legend: { position: 'absolute', top: 6, right: 8, display: 'flex', gap: 10, fontSize: 10, opacity: 0.75, pointerEvents: 'none' },
};
