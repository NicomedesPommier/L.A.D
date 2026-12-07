// L.A.D. — Parameter Sweep / Auto-tune (human-in-the-loop experiments, v1)
import React, { useEffect, useMemo, useRef, useState } from 'react';
import { Handle, Position, useReactFlow, useStore } from '@xyflow/react';
import {
  PARAMETER_FIELDS, METRIC_OPTIONS, makeGridPlan, makeAutoPlan,
  advanceAutoPlan, evaluateTrial, summarizeSweep, createSweepReport,
  getTrialId,
} from '../../sweep/parameterSweepEngine';

const INPUT = {
  border: '1px solid #475569', borderRadius: 6, background: '#0f172a',
  color: '#e2e8f0', padding: '6px', width: '100%', boxSizing: 'border-box',
};
const LABEL = { display: 'grid', gap: 3, fontSize: 12 };
const BUTTON = { padding: '8px 10px', border: 0, borderRadius: 7,
  background: '#0891b2', color: 'white', fontWeight: 700, cursor: 'pointer' };
const CONFIG = {
  pidController: 'kp = 0.5, 1, 1.5\nki = 0, 0.05\nkd = 0.1',
  purePursuit: 'lookahead = 0.4, 0.6, 0.8, 1.0',
  stanleyController: 'stanleyGain = 0.5, 1.0, 1.5, 2.0',
};
const TYPE_LABEL = {
  pidController: 'PID', purePursuit: 'Pure Pursuit', stanleyController: 'Stanley',
};
const fmt = (v) => Number.isFinite(v) ? Number(v).toFixed(4) : '—';
const signature = (v) => JSON.stringify(v);

function connectedReport(nodes, edges, id) {
  const incoming = edges.find((e) => e.target === id && e.targetHandle === 'trial_report');
  const source = nodes.find((n) => n.id === incoming?.source);
  return source?.data?.trialReport || source?.data?.report || null;
}

function downloadJson(fileName, body) {
  const blob = new Blob([JSON.stringify(body, null, 2)], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const anchor = document.createElement('a');
  anchor.href = url;
  anchor.download = fileName;
  document.body.appendChild(anchor);
  anchor.click();
  anchor.remove();
  URL.revokeObjectURL(url);
}

export default function ParameterSweepNode({ id, data, selected }) {
  const nodes = useStore((s) => s.nodes);
  const edges = useStore((s) => s.edges);
  const { setNodes } = useReactFlow();
  const signatureRef = useRef('');

  const [controllerType, setControllerType] = useState(data?.controllerType || 'pidController');
  const [targetId, setTargetId] = useState(data?.targetId || '');
  const [mode, setMode] = useState(data?.mode || 'grid');
  const [gridText, setGridText] = useState(data?.gridText || CONFIG.pidController);
  const [metric, setMetric] = useState(data?.metric || 'rmsCrossTrackError');
  const [runsPerCase, setRunsPerCase] = useState(String(data?.runsPerCase ?? '1'));
  const [autoKey, setAutoKey] = useState(data?.autoKey || 'kp');
  const [autoMin, setAutoMin] = useState(String(data?.autoMin ?? '0.1'));
  const [autoMax, setAutoMax] = useState(String(data?.autoMax ?? '3.0'));
  const [maxCases, setMaxCases] = useState(String(data?.maxCases ?? '12'));
  const [plan, setPlan] = useState(data?.sweepPlan || null);
  const [observations, setObservations] = useState(data?.sweepObservations || []);
  const [applied, setApplied] = useState(null);
  const [error, setError] = useState('');
  const [info, setInfo] = useState('');

  const controllers = useMemo(() => nodes.filter((n) => Boolean(PARAMETER_FIELDS[n.type])), [nodes]);
  const target = controllers.find((c) => c.id === targetId && c.type === controllerType);
  const trialReport = connectedReport(nodes, edges, id);
  const summary = useMemo(() => plan ? summarizeSweep(plan, observations) : null, [plan, observations]);
  const next = summary?.next || null;
  const candidateFields = Object.keys(PARAMETER_FIELDS[controllerType] || {});

  const onType = (value) => {
    setControllerType(value);
    setTargetId('');
    setAutoKey(Object.keys(PARAMETER_FIELDS[value])[0]);
    setGridText(CONFIG[value]);
    setPlan(null); setObservations([]); setApplied(null); setError(''); setInfo('');
  };

  const initializePlan = () => {
    try {
      if (!target) throw new Error('Select a controller block on this canvas');
      const nextPlan = mode === 'grid'
        ? makeGridPlan({ controllerType, text: gridText, runsPerCase, metric })
        : makeAutoPlan({ controllerType, key: autoKey, min: autoMin, max: autoMax,
          baseConfig: target.data || {}, runsPerCase, metric, maxCases });
      setPlan(nextPlan);
      setObservations([]);
      setApplied(null);
      setError('');
      setInfo(`${nextPlan.candidates.length} configuration(s) ready. Apply a configuration before recording each trial.`);
    } catch (e) { setError(e.message); }
  };

  const applyCandidate = () => {
    try {
      if (!target || !next) throw new Error('No controller or pending configuration');
      const changes = Object.fromEntries(Object.entries(next.params).map(([k, v]) => [k, String(v)]));
      // One local UI transaction, no ROS parameter service, code deployment, or vehicle movement.
      setNodes((old) => old.map((n) => n.id !== target.id ? n : ({
        ...n,
        data: {
          ...n.data, ...changes,
          ...(n.type === 'stanleyController' ? {
            config: { ...(n.data?.config || {}), ...next.params },
            value: { ...(n.data?.value || {}),
              config: { ...(n.data?.value?.config || {}), ...next.params } },
          } : {}),
          sweepApplied: { sweepNodeId: id, candidateId: next.id },
        },
      })));
      setApplied({ candidateId: next.id, seenTrialId: getTrialId(trialReport), at: new Date().toISOString() });
      setInfo(`Applied ${next.id} to visual block. Deploy/run controller, reset trial initial conditions, then record a NEW trial.`);
      setError('');
    } catch (e) { setError(e.message); }
  };

  const acceptTrial = () => {
    try {
      if (!applied || !next || applied.candidateId !== next.id) throw new Error('Apply the current candidate first');
      const reportId = getTrialId(trialReport);
      if (!reportId || reportId === applied.seenTrialId) throw new Error('No NEW trial_report since applying this candidate');
      const obs = evaluateTrial(trialReport, plan.metric, observations.map((o) => o.trialId));
      const nextObs = [...observations, { ...obs, candidateId: next.id, params: next.params,
        appliedAt: applied.at, targetNodeId: target.id }];
      setObservations(nextObs);
      setApplied(null); // require explicit re-apply and reset before every new run
      setPlan((oldPlan) => {
        if (!oldPlan) return oldPlan;
        return oldPlan.kind === 'auto' ? advanceAutoPlan(oldPlan, summarizeSweep(oldPlan, nextObs).rows) : oldPlan;
      });
      setInfo(`Recorded ${obs.trialId} (${plan.metric}=${fmt(obs.value)}). Repeat or apply next candidate.`);
      setError('');
    } catch (e) { setError(e.message); }
  };

  const markFailed = () => {
    try {
      if (!applied || !next || applied.candidateId !== next.id) throw new Error('Apply a candidate first');
      const fail = {
        trialId: `manual_failure_${id}_${Date.now()}`, value: null,
        outcome: 'failed', failureReason: 'Operator-marked failed or incomplete trial',
        recordedAt: new Date().toISOString(), candidateId: next.id,
        params: next.params, appliedAt: applied.at, targetNodeId: target?.id,
      };
      const nextObs = [...observations, fail];
      setObservations(nextObs);
      setApplied(null);
      setPlan((oldPlan) => oldPlan?.kind === 'auto'
        ? advanceAutoPlan(oldPlan, summarizeSweep(oldPlan, nextObs).rows) : oldPlan);
      setInfo(`Marked ${next.id} trial as failed (counts toward budget; ineligible for best).`);
      setError('');
    } catch (e) { setError(e.message); }
  };

  const exportResults = () => {
    if (!plan) return;
    downloadJson(`lad_sweep_${Date.now()}.json`, createSweepReport(plan, observations, {
      sweepNodeId: id, targetNodeId: targetId, controllerType, mode,
      experimentalControl: 'external-manual',
    }));
  };

  const payload = useMemo(() => ({
    inputType: 'parameterSweep', outputType: 'parameterSweepReport',
    controllerType, targetId, mode, gridText, metric, runsPerCase, autoKey, autoMin, autoMax, maxCases,
    sweepPlan: plan, sweepObservations: observations,
    sweepReport: summary ? {
      schema: 'lad.parameter-sweep.v1', provenance: 'trial-reports-with-operator-failure-annotations',
      ...summary,
    } : null,
    bestParams: summary?.best?.params || null,
    nextParams: summary?.next?.params || null,
    value: summary,
  }), [controllerType, targetId, mode, gridText, metric, runsPerCase, autoKey,
    autoMin, autoMax, maxCases, plan, observations, summary]);

  useEffect(() => {
    const key = signature(payload);
    if (key === signatureRef.current) return;
    signatureRef.current = key;
    if (typeof data?.onChange === 'function') data.onChange(id, payload);
    if (typeof data?.onNodeDataChange === 'function') data.onNodeDataChange(id, payload);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [id, payload]);

  return (
    <div className={`parameter-sweep-node ${selected ? 'selected' : ''}`}
      style={{ width: 405, background: '#0f172a', color: '#e2e8f0', padding: 14,
        border: `2px solid ${selected ? '#22d3ee' : '#475569'}`, borderRadius: 12,
        boxShadow: '0 12px 28px #02061766', display: 'grid', gap: 9 }}>
      <Handle type="target" id="trial_report" position={Position.Left}
        style={{ top: 92, background: '#22c55e', width: 12, height: 12 }} />
      <Handle type="source" id="sweep_report" position={Position.Right}
        style={{ top: 92, background: '#a78bfa', width: 12, height: 12 }} />
      <Handle type="source" id="best_params" position={Position.Right}
        style={{ top: 140, background: '#facc15', width: 12, height: 12 }} />
      <Handle type="source" id="next_params" position={Position.Right}
        style={{ top: 188, background: '#38bdf8', width: 12, height: 12 }} />
      <strong>Parameter Sweep / Auto-tune</strong>
      <small>Experiment planner · consumes real trial reports · no automatic ROS deployment</small>
      <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 8 }}>
        <label style={LABEL}>Controller type
          <select className="nodrag" style={INPUT} value={controllerType} disabled={Boolean(plan)} onChange={(e) => onType(e.target.value)}>
            {Object.entries(TYPE_LABEL).map(([k, v]) => <option key={k} value={k}>{v}</option>)}
          </select>
        </label>
        <label style={LABEL}>Mode
          <select className="nodrag" style={INPUT} value={mode} disabled={Boolean(plan)} onChange={(e) => setMode(e.target.value)}>
            <option value="grid">Grid sweep</option><option value="auto">Adaptive search (1D)</option>
          </select>
        </label>
      </div>
      <label style={LABEL}>Apply parameters to visual controller
        <select className="nodrag" style={INPUT} value={targetId} disabled={Boolean(plan)} onChange={(e) => setTargetId(e.target.value)}>
          <option value="">Select a controller…</option>
          {controllers.filter((n) => n.type === controllerType).map((n) => (
            <option key={n.id} value={n.id}>{n.data?.nodeName || n.data?.controllerName || n.id}</option>
          ))}
        </select>
      </label>
      {mode === 'grid' ? (
        <label style={LABEL}>Grid definitions (one parameter per line)
          <textarea className="nodrag nowheel" rows={4} style={INPUT} value={gridText}
            disabled={Boolean(plan)} onChange={(e) => setGridText(e.target.value)} />
          <small>Example: kp = 0.5, 1.0, 1.5 or kp = 0.5:1.5:0.5</small>
        </label>
      ) : (
        <div style={{ display: 'grid', gap: 7 }}>
          <label style={LABEL}>Optimized parameter (single-parameter local search)
            <select className="nodrag" style={INPUT} value={autoKey} disabled={Boolean(plan)} onChange={(e) => setAutoKey(e.target.value)}>
              {candidateFields.map((k) => <option key={k} value={k}>{k}</option>)}
            </select>
          </label>
          <div style={{ display: 'grid', gridTemplateColumns: 'repeat(3, 1fr)', gap: 6 }}>
            <label style={LABEL}>Min<input className="nodrag" style={INPUT} value={autoMin} disabled={Boolean(plan)} onChange={(e) => setAutoMin(e.target.value)} /></label>
            <label style={LABEL}>Max<input className="nodrag" style={INPUT} value={autoMax} disabled={Boolean(plan)} onChange={(e) => setAutoMax(e.target.value)} /></label>
            <label style={LABEL}>Budget<input className="nodrag" style={INPUT} value={maxCases} disabled={Boolean(plan)} onChange={(e) => setMaxCases(e.target.value)} /></label>
          </div>
        </div>
      )}
      <div style={{ display: 'grid', gridTemplateColumns: '1fr 110px', gap: 8 }}>
        <label style={LABEL}>Objective
          <select className="nodrag" style={INPUT} value={metric} disabled={Boolean(plan)} onChange={(e) => setMetric(e.target.value)}>
            {Object.entries(METRIC_OPTIONS).map(([k, v]) => <option key={k} value={k}>{v.label}</option>)}
          </select>
        </label>
        <label style={LABEL}>Runs/case
          <input className="nodrag" type="number" min="1" max="20" style={INPUT}
            value={runsPerCase} disabled={Boolean(plan)} onChange={(e) => setRunsPerCase(e.target.value)} />
        </label>
      </div>
      <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 8 }}>
        <button type="button" disabled={Boolean(plan)} style={BUTTON} onClick={initializePlan}>Build experiment plan</button>
        <button type="button" style={{ ...BUTTON, background: '#475569' }} onClick={() => {
          setPlan(null); setObservations([]); setApplied(null); setError(''); setInfo('Plan reset.');
        }}>Reset plan</button>
      </div>
      {summary && <div style={{ border: '1px solid #475569', borderRadius: 8, padding: 9, display: 'grid', gap: 5, fontSize: 12 }}>
        <strong>{summary.completedCases}/{summary.totalCases} configurations evaluated</strong>
        <span>Latest trial report: {getTrialId(trialReport) || 'not connected'}</span>
        {next ? <>
          <span>Next: <strong>{next.id}</strong> · {next.count}/{next.required} trials</span>
          <code style={{ whiteSpace: 'pre-wrap' }}>{JSON.stringify(next.params)}</code>
          <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: 7 }}>
            <button type="button" style={BUTTON} disabled={!target} onClick={applyCandidate}>1 · Apply</button>
            <button type="button" style={{ ...BUTTON, background: '#15803d' }}
              disabled={!applied || !trialReport} onClick={acceptTrial}>2 · Accept report</button>
          </div>
          <button type="button" style={{ ...BUTTON, background: '#9a3412' }}
            disabled={!applied} onClick={markFailed}>Mark attempted trial failed / incomplete</button>
        </> : <strong>{plan?.kind === 'grid' ? 'Sweep complete' : 'Search budget exhausted or no new candidate'}</strong>}
        {summary.best && <span style={{ color: '#a3e635' }}>
          Best complete: {summary.best.id} · mean {fmt(summary.best.meanMetric)} · {JSON.stringify(summary.best.params)}
        </span>}
        <button type="button" style={{ ...BUTTON, background: '#7c3aed' }} onClick={exportResults}>Export experiment JSON</button>
      </div>}
      {error && <div style={{ color: '#fca5a5', border: '1px solid #ef4444', borderRadius: 5,
        fontSize: 12, padding: 6 }}>{error}</div>}
      {info && <small style={{ color: '#a5f3fc' }}>{info}</small>}
      <small style={{ color: '#fbbf24', lineHeight: 1.4 }}>
        A visual parameter change does not update a running ROS 2 process. Regenerate/deploy the controller,
        reset the QCar/simulator and record a new completed trial for each case. Demo samples are rejected.
      </small>
    </div>
  );
}
