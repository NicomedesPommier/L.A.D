// =============================================================================
// FILE: src/components/rosgraph/rosGraphModel.js
// Live ROS graph (like rqt_graph "Nodes/Topics") — data + layout, no React.
//
//   fetchRosGraph(ros)        rosapi via rosbridge → { nodes:[{name, pubs, subs}], types }
//   buildGraph(raw, opts)     filter to a workspace namespace, hide ROS internals,
//                             → { vertices, edges } (bipartite: node → topic → node)
//   layoutGraph(graph)        layered left→right layout; feedback loops become
//                             back edges (drawn as return arcs) instead of chaos
//
// Data source: /rosapi/nodes + /rosapi/node_details + /rosapi/topics (rosapi is
// launched with rosbridge, ENABLE_ROSAPI=1) — nothing to install in the container.
// =============================================================================

// Never interesting in a teaching graph.
const HIDDEN_TOPICS = new Set(['/rosout', '/parameter_events']);
const HIDDEN_NODE_PATTERNS = [
  /^\/rosapi/, /^\/_ros2cli/, /^\/launch_ros_/, /^\/transform_listener_impl/,
  /^\/ros2cli/, /^\/_?daemon/,
];
const ROSBRIDGE = /^\/rosbridge_websocket$/;

const withTimeout = (p, ms) => Promise.race([
  p, new Promise((_, rej) => setTimeout(() => rej(new Error('timeout')), ms)),
]);

function call(ros, method, ...args) {
  return withTimeout(new Promise((resolve, reject) => {
    try { ros[method](...args, resolve, reject); } catch (e) { reject(e); }
  }), 3000);
}

/** Ask rosapi for every node's publishers/subscribers + all topic types. */
export async function fetchRosGraph(ros) {
  const names = [...new Set(await call(ros, 'getNodes'))];   // ROS 2 can list a name twice
  const details = await Promise.all(names.map((name) =>
    withTimeout(new Promise((resolve) => {
      try {
        ros.getNodeDetails(name, (subs, pubs) => resolve({ name, subs: subs || [], pubs: pubs || [] }),
          () => resolve(null));
      } catch { resolve(null); }
    }), 3000).catch(() => null)));
  let types = {};
  try {
    const t = await call(ros, 'getTopics');
    (t.topics || []).forEach((name, i) => { types[name] = t.types?.[i] || ''; });
  } catch { types = {}; }
  return { nodes: details.filter(Boolean), types };
}

/**
 * opts.namespace  '/ws_<id>' — workspace scope keeps its topics + the nodes on them
 * opts.scope      'workspace' | 'all'
 * opts.showSim    include the browser simulator (rosbridge) node
 * opts.hideLeaves drop topics nobody publishes or nobody subscribes (rqt_graph's
 *                 default "Hide: leaf topics") — keeps the picture readable
 */
export function buildGraph(raw, { namespace = '', scope = 'workspace', showSim = true, hideLeaves = true } = {}) {
  const ns = namespace.replace(/\/$/, '');
  const inScope = (topic) => !HIDDEN_TOPICS.has(topic)
    && (scope === 'all' || !ns || topic.startsWith(`${ns}/`));
  const hiddenNode = (n) => HIDDEN_NODE_PATTERNS.some((re) => re.test(n)) || (!showSim && ROSBRIDGE.test(n));
  const shortTopic = (t) => (ns && t.startsWith(`${ns}/`) ? t.slice(ns.length) : t);

  const vertices = new Map();
  const edges = [];
  const addV = (id, kind, label, extra = {}) => {
    if (!vertices.has(id)) vertices.set(id, { id, kind, label, pubs: [], subs: [], ...extra });
    return vertices.get(id);
  };
  for (const n of raw.nodes) {
    if (hiddenNode(n.name)) continue;
    const pubs = n.pubs.filter(inScope), subs = n.subs.filter(inScope);
    if (!pubs.length && !subs.length) continue;
    const isSim = ROSBRIDGE.test(n.name);
    const nodeId = `n:${n.name}`;
    const v = addV(nodeId, isSim ? 'sim' : 'node', isSim ? 'browser simulator (rosbridge)' : n.name, { full: n.name });
    for (const t of pubs) {
      addV(`t:${t}`, 'topic', shortTopic(t), { full: t, type: raw.types[t] || '' }).pubs.push(n.name);
      v.pubs.push(t);
      edges.push({ from: nodeId, to: `t:${t}` });
    }
    for (const t of subs) {
      addV(`t:${t}`, 'topic', shortTopic(t), { full: t, type: raw.types[t] || '' }).subs.push(n.name);
      v.subs.push(t);
      edges.push({ from: `t:${t}`, to: nodeId });
    }
  }
  if (hideLeaves) {
    const leaf = new Set([...vertices.values()]
      .filter((v) => v.kind === 'topic' && (!v.pubs.length || !v.subs.length)).map((v) => v.id));
    return {
      vertices: [...vertices.values()].filter((v) => !leaf.has(v.id)),
      edges: edges.filter((e) => !leaf.has(e.from) && !leaf.has(e.to)),
    };
  }
  return { vertices: [...vertices.values()], edges };
}

/** Stable key: re-layout only when the graph's structure actually changes. */
export const graphSignature = (g) => g.edges.map((e) => `${e.from}>${e.to}`).sort().join('|');

const MAX_LABEL = 24;
/** Long names keep their informative END ('…/csi_front/image/compressed'); full name on hover. */
export const shortLabel = (s) => (s.length > MAX_LABEL ? `…${s.slice(-(MAX_LABEL - 1))}` : s);
const textW = (s) => Math.max(70, shortLabel(s).length * 6.6 + 22);

/**
 * Layered (Sugiyama-style, simplified) layout:
 *  1. break cycles with a DFS that starts at the simulator, so the sim sits on
 *     the left and the control loop's /cmd_vel → sim edge is the back edge;
 *  2. longest-path layering on what's left (a DAG);
 *  3. a few barycentre sweeps to reduce crossings;
 *  4. coordinates.
 * dir: 'LR' (layers are columns, left → right) or 'TB' (layers are rows, top → bottom).
 * Returns { boxes: Map(id → {x, y, w, h}), back: Set(edge index), width, height, dir }.
 */
export function layoutGraph(g, dir = 'LR') {
  const ids = g.vertices.map((v) => v.id);
  const out = new Map(ids.map((id) => [id, []]));
  g.edges.forEach((e, i) => out.get(e.from)?.push({ to: e.to, i }));

  // 1. cycle breaking
  const back = new Set(), state = new Map();
  const roots = [...ids].sort((a, b) => {
    const rank = (id) => (id.startsWith('n:/rosbridge') ? 0 : g.edges.some((e) => e.to === id) ? 2 : 1);
    return rank(a) - rank(b);
  });
  const dfs = (u) => {
    state.set(u, 1);
    for (const { to, i } of out.get(u) || []) {
      if (state.get(to) === 1) back.add(i);
      else if (!state.get(to)) dfs(to);
    }
    state.set(u, 2);
  };
  roots.forEach((r) => { if (!state.get(r)) dfs(r); });

  // 2. longest-path layering
  const layer = new Map(ids.map((id) => [id, 0]));
  for (let pass = 0; pass < ids.length; pass++) {
    let changed = false;
    g.edges.forEach((e, i) => {
      if (back.has(i)) return;
      const want = layer.get(e.from) + 1;
      if (want > layer.get(e.to)) { layer.set(e.to, want); changed = true; }
    });
    if (!changed) break;
  }
  const nLayers = Math.max(0, ...layer.values()) + 1;
  const layers = Array.from({ length: nLayers }, () => []);
  ids.forEach((id) => layers[layer.get(id)].push(id));

  // 3. barycentre ordering
  const pos = new Map();
  const index = () => layers.forEach((L) => L.forEach((id, k) => pos.set(id, k)));
  index();
  const neighbours = (id, dir) => g.edges
    .filter((e, i) => !back.has(i) && (dir < 0 ? e.to === id : e.from === id))
    .map((e) => (dir < 0 ? e.from : e.to));
  for (let sweep = 0; sweep < 6; sweep++) {
    const dir = sweep % 2 === 0 ? -1 : 1;
    const order = dir < 0 ? layers.slice(1) : layers.slice(0, -1).reverse();
    for (const L of order) {
      const bc = new Map(L.map((id) => {
        const nb = neighbours(id, dir);
        return [id, nb.length ? nb.reduce((s, n) => s + pos.get(n), 0) / nb.length : pos.get(id)];
      }));
      L.sort((a, b) => bc.get(a) - bc.get(b));
      L.forEach((id, k) => pos.set(id, k));
    }
  }

  // 4. coordinates
  const label = new Map(g.vertices.map((v) => [v.id, v.label]));
  const H = 30;
  const boxes = new Map();
  if (dir === 'TB') {
    // Layers are rows; boxes sit side by side, each row centred.
    const RGAP = 46, CGAP = 16;
    const rowW = layers.map((L) => L.reduce((s, id) => s + textW(label.get(id)), 0) + CGAP * Math.max(0, L.length - 1));
    const widest = Math.max(1, ...rowW);
    layers.forEach((L, li) => {
      let x = 20 + (widest - rowW[li]) / 2;
      L.forEach((id) => {
        const w = textW(label.get(id));
        boxes.set(id, { x, y: 20 + li * (H + RGAP), w, h: H });
        x += w + CGAP;
      });
    });
    return { boxes, back, dir, width: widest + 40, height: 40 + layers.length * (H + RGAP) - RGAP };
  }
  const VGAP = 18, HGAP = 48;
  const colW = layers.map((L) => Math.max(0, ...L.map((id) => textW(label.get(id)))));
  const tallest = Math.max(1, ...layers.map((L) => L.length));
  let x = 20;
  layers.forEach((L, li) => {
    const offset = ((tallest - L.length) * (H + VGAP)) / 2;
    L.forEach((id, k) => {
      const w = textW(label.get(id));
      boxes.set(id, { x: x + (colW[li] - w) / 2, y: 20 + offset + k * (H + VGAP), w, h: H });
    });
    x += colW[li] + HGAP;
  });
  return { boxes, back, dir, width: x - HGAP + 20, height: 40 + tallest * (H + VGAP) };
}
