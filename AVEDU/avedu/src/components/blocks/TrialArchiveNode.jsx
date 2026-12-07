// L.A.D. — Trial Archive (results-only MVP; does NOT start rosbag2).
import React, { useEffect, useMemo, useRef, useState } from 'react';
import { Handle, Position, useStore } from '@xyflow/react';
import {
  createEmptyArchive, readTrialArchive, saveTrialArchive,
  createTrialManifest, addTrialToArchive, archiveToCsv,
  makeArchiveExport, MAX_ARCHIVED_TRIALS, RECORDING_POLICIES,
} from '../../trials/trialArchive';

const inputStyle = {
  width: '100%', boxSizing: 'border-box', border: '1px solid #475569',
  borderRadius: 6, background: '#0f172a', color: '#e2e8f0', padding: 6,
};
const buttonStyle = { background: '#0891b2', border: 0, borderRadius: 6,
  color: 'white', fontWeight: 700, padding: 8, cursor: 'pointer' };
const LABEL = { display: 'grid', gap: 4, fontSize: 12 };

function linked(nodes, edges, nodeId, handle) {
  const edge = edges.find((e) => e.target === nodeId && e.targetHandle === handle);
  return edge ? nodes.find((n) => n.id === edge.source) || null : null;
}
function download(name, content, mime) {
  const url = URL.createObjectURL(new Blob([content], { type: mime }));
  const link = document.createElement('a');
  link.href = url;
  link.download = name;
  document.body.appendChild(link);
  link.click();
  link.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
function deriveSweepContext(source, nodes) {
  if (!source) return null;
  const s = source.data || {};
  const target = nodes.find((n) => n.id === s.targetId);
  const appliedCase = target?.data?.sweepApplied?.candidateId || null;
  const candidate = (s.sweepPlan?.candidates || []).find((c) => c.id === appliedCase) || null;
  return {
    nodeId: source.id,
    kind: s.sweepPlan?.kind || s.mode || null,
    metric: s.sweepPlan?.metric || s.metric || null,
    candidate,
  };
}

export default function TrialArchiveNode({ id, data, selected }) {
  const nodes = useStore((s) => s.nodes);
  const edges = useStore((s) => s.edges);
  const workspace = String(data?.canvasId || 'local');
  const storageKey = `lad.trial_archive.v1:${workspace}:${id}`;
  const [policy, setPolicy] = useState(data?.recordingPolicy || RECORDING_POLICIES.RESULTS_ONLY);
  const [gitCommit, setGitCommit] = useState(data?.gitCommit || '');
  const [rosDistro, setRosDistro] = useState(data?.rosDistro || 'humble');
  const [randomSeed, setRandomSeed] = useState(data?.randomSeed || '');
  const [namespace, setNamespace] = useState(data?.namespace || '');
  const [archive, setArchive] = useState(() => readTrialArchive(
    typeof window === 'undefined' ? null : window.localStorage,
    storageKey
  ));
  const [message, setMessage] = useState('Waiting for trial_report.');
  const [storageWarning, setStorageWarning] = useState('');
  const publishSignature = useRef('');
  const archiveRef = useRef(archive);
  const source = linked(nodes, edges, id, 'trial_report');
  const report = source?.data?.trialReport || source?.data?.report || null;
  const sweepSource = linked(nodes, edges, id, 'sweep_context');
  const sweepContext = deriveSweepContext(sweepSource, nodes);
  const sweepSignature = JSON.stringify(sweepContext);
  const reportId = typeof report?.trialId === 'string' ? report.trialId.trim() : '';
  const count = archive.trials.length;
  const eligibleCount = useMemo(() => archive.trials.filter((t) => t.eligibleForBenchmark).length, [archive]);

  // Persist results on receipt, NOT on demand. Duplicate ids are ignored after remount/reconnect.
  // Intentionally does not attempt to start rosbag from the browser.
  useEffect(() => {
    if (!reportId) return;
    if (archiveRef.current.trials.some((t) => t.trialId === reportId)) return;
    try {
      const manifest = createTrialManifest(report, {
        policy, sweep: sweepContext, namespace, gitCommit, rosDistro,
        randomSeed: randomSeed === '' ? null : randomSeed,
      });
      const result = addTrialToArchive(archiveRef.current, manifest);
      if (!result.added) {
        if (result.reason === 'archive_full') setMessage(`Archive full (${MAX_ARCHIVED_TRIALS}). Export before clearing or using another archive.`);
        return;
      }
      const storage = typeof window === 'undefined' ? null : window.localStorage;
      const persisted = saveTrialArchive(storage, storageKey, result.archive);
      if (!persisted.ok) {
        setStorageWarning(`Not persisted in browser (${persisted.reason}). Export JSON now to preserve results.`);
      } else {
        setStorageWarning('');
      }
      archiveRef.current = result.archive;
      setArchive(result.archive);
      setMessage(`Captured ${reportId}: ${manifest.eligibleForBenchmark ? 'eligible' : 'incomplete/demo/unverified'}.`);
    } catch (e) { setMessage(`Cannot archive trial: ${e.message}`); }
    // Deliberately capture one immutable snapshot per report id; not every ReactFlow data render.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [reportId, report, storageKey]);

  const payload = useMemo(() => ({
    inputType: 'trialArchive', outputType: 'trialArchive',
    recordingPolicy: policy, gitCommit, rosDistro, randomSeed, namespace,
    archiveSchema: archive.schema, trialCount: count, eligibleCount,
    latestTrial: archive.trials[count - 1] || null,
    archiveManifest: archive, value: { trialCount: count, eligibleCount },
  }), [policy, gitCommit, rosDistro, randomSeed, namespace, archive, count, eligibleCount]);

  useEffect(() => {
    const sig = JSON.stringify(payload);
    if (publishSignature.current === sig) return;
    publishSignature.current = sig;
    if (typeof data?.onChange === 'function') data.onChange(id, payload);
    if (typeof data?.onNodeDataChange === 'function') data.onNodeDataChange(id, payload);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [id, payload]);

  const exportJson = () => download(
    `lad_trials_${Date.now()}.json`,
    JSON.stringify(makeArchiveExport(archive, { workspace }), null, 2),
    'application/json'
  );
  const exportCsv = () => download(`lad_trials_${Date.now()}.csv`, archiveToCsv(archive), 'text/csv');
  const clearArchive = () => {
    if (!window.confirm(`Delete ${count} locally stored trial records? Export JSON first.`)) return;
    const empty = createEmptyArchive();
    const persisted = saveTrialArchive(window.localStorage, storageKey, empty);
    if (!persisted.ok) { setMessage(`Failed to clear: ${persisted.reason}`); return; }
    archiveRef.current = empty;
    setArchive(empty);
    setStorageWarning('');
    setMessage('Local trial archive cleared.');
  };

  return (
    <div className={`trial-archive-node ${selected ? 'selected' : ''}`} style={{
      width: 370, background: '#0f172a', color: '#e2e8f0', borderRadius: 12,
      border: `2px solid ${selected ? '#22d3ee' : '#475569'}`, padding: 13,
      display: 'grid', gap: 8, fontSize: 12,
    }}>
      <Handle type="target" id="trial_report" position={Position.Left} style={{ top: 85, background: '#22c55e' }} />
      <Handle type="target" id="sweep_context" position={Position.Left} style={{ top: 140, background: '#a78bfa' }} />
      <Handle type="source" id="archive" position={Position.Right} style={{ top: 85, background: '#22d3ee' }} />
      <Handle type="source" id="latest_trial" position={Position.Right} style={{ top: 140, background: '#22c55e' }} />
      <strong style={{ fontSize: 15 }}>Reproducible Trials · Trial Archive</strong>
      <small>Auto-saves compact metadata + KPIs when a new trial_report arrives.</small>
      <label style={LABEL}>Recording policy
        <select className="nodrag" style={inputStyle} value={policy} onChange={(e) => setPolicy(e.target.value)}>
          <option value="results_only">Results only (default; no bag)</option>
          <option value="record_all">Record all (backend not connected)</option>
        </select>
      </label>
      {policy === RECORDING_POLICIES.RECORD_ALL && (
        <div style={{ color: '#fbbf24', border: '1px solid #b45309', borderRadius: 6, padding: 7 }}>
          ⚠️ ROS bag recording is NOT active. This mode only tags the archive entry as needing backend recording.
          Select Results only for usable experiments until a rosbag2 service is connected.
        </div>
      )}
      <details className="nowheel nodrag">
        <summary style={{ cursor: 'pointer' }}>Experimental provenance (optional)</summary>
        <div style={{ display: 'grid', gap: 7, paddingTop: 8 }}>
          <label style={LABEL}>Git commit<input style={inputStyle} value={gitCommit} onChange={(e) => setGitCommit(e.target.value)} /></label>
          <label style={LABEL}>ROS distro<input style={inputStyle} value={rosDistro} onChange={(e) => setRosDistro(e.target.value)} /></label>
          <label style={LABEL}>Random seed<input style={inputStyle} value={randomSeed} onChange={(e) => setRandomSeed(e.target.value)} /></label>
          <label style={LABEL}>Workspace namespace<input style={inputStyle} value={namespace} onChange={(e) => setNamespace(e.target.value)} /></label>
        </div>
      </details>
      <div style={{ border: '1px solid #334155', borderRadius: 8, padding: 8, display: 'grid', gap: 4 }}>
        <strong>Captured trials: {count}/{MAX_ARCHIVED_TRIALS}</strong>
        <span>Eligible successful trials: {eligibleCount}</span>
        <span>Latest input: {reportId || 'none'}</span>
        <span>Sweep: {sweepSource ? (sweepContext?.candidate?.id || 'connected (candidate unknown)') : 'not connected'}</span>
        <span style={{ color: '#a5f3fc', overflowWrap: 'anywhere' }}>{message}</span>
      </div>
      {storageWarning && <div style={{ color: '#fca5a5' }}>{storageWarning}</div>}
      <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 8 }}>
        <button type="button" onClick={exportJson} style={buttonStyle}>Export JSON</button>
        <button type="button" onClick={exportCsv} style={{ ...buttonStyle, background: '#7c3aed' }}>Export CSV</button>
      </div>
      <button type="button" style={{ ...buttonStyle, background: '#9a3412' }} onClick={clearArchive}>Clear local archive</button>
      <small style={{ color: '#fbbf24', lineHeight: 1.45 }}>
        Stored in this browser and canvas snapshot, not a server database. Export frequently. No rosbag2
        recording, automatic vehicle reset, replay, or guaranteed deterministic execution in v1.
        Map/TF, simulation seed, controller deployment, and start pose must be verified separately.
      </small>
    </div>
  );
}
