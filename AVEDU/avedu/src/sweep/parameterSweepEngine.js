/**
 * L.A.D. Parameter Sweep / Auto-tune v1 — pure, side-effect-free experiment logic.
 * No synthetic scores and no implicit deployment or movement of a vehicle.
 * Experiments need external, independently recorded trial_report inputs.
 */
export const PARAMETER_FIELDS = Object.freeze({
  pidController: Object.freeze({
    kp: { min: 0, max: 100 }, ki: { min: 0, max: 100 }, kd: { min: 0, max: 100 },
  }),
  purePursuit: Object.freeze({
    speed: { min: 0.01, max: 5 }, lookahead: { min: 0.05, max: 30 },
    goalTolerance: { min: 0.01, max: 10 },
  }),
  stanleyController: Object.freeze({
    stanleyGain: { min: 0, max: 100 }, cruiseSpeed: { min: 0.01, max: 5 },
    softeningTerm: { min: 0.001, max: 10 }, wheelbase: { min: 0.01, max: 10 },
    maxSteering: { min: 0.01, max: 1.2 },
  }),
});

export const METRIC_OPTIONS = Object.freeze({
  rmsCrossTrackError: { label: 'RMS cross-track error [m]', goal: 'min' },
  maxCrossTrackError: { label: 'Maximum cross-track error [m]', goal: 'min' },
  lapTimeSec: { label: 'Lap time [s]', goal: 'min' },
  steeringSmoothness: { label: 'Steering smoothness (lower is better)', goal: 'min' },
});

const MAX_GRID_CASES = 128;
const finite = (v) => v !== null && v !== undefined && v !== '' && Number.isFinite(Number(v));
const round = (n) => Number(n.toPrecision(12));
export function assertParameter(type, key, value) {
  const contract = PARAMETER_FIELDS[type]?.[key];
  if (!contract) throw new Error(`Unsupported parameter ${type}.${key}`);
  if (!finite(value)) throw new Error(`${key} must be a finite numeric value`);
  const n = Number(value);
  if (n < contract.min || n > contract.max) {
    throw new Error(`${key} must be between ${contract.min} and ${contract.max}`);
  }
  return n;
}

/** lines: `kp = 0.5, 1.0, 1.5` or `lookahead = 0.4:1.0:0.2` */
export function parseGridText(controllerType, text, maxCases = MAX_GRID_CASES) {
  if (!PARAMETER_FIELDS[controllerType]) throw new Error('Choose a supported controller type');
  const fields = [];
  const used = new Set();
  const lines = String(text || '').split(/\r?\n/).map((s) => s.trim()).filter((s) => s && !s.startsWith('#'));
  if (!lines.length) throw new Error('Specify one or more parameter ranges');
  let combinations = 1;
  lines.forEach((line) => {
    const match = line.match(/^([a-zA-Z]\w*)\s*=\s*(.+)$/);
    if (!match) throw new Error(`Invalid parameter line: ${line}`);
    const [, key, expr] = match;
    if (used.has(key)) throw new Error(`Repeated parameter: ${key}`);
    used.add(key);
    let values;
    if (expr.includes(':')) {
      const bounds = expr.split(':').map((s) => s.trim());
      if (bounds.length !== 3 || !bounds.every(finite)) throw new Error(`Invalid range for ${key}`);
      const [start, stop, step] = bounds.map(Number);
      if (step <= 0 || stop < start) throw new Error(`${key} requires positive step and ascending bounds`);
      const count = Math.floor((stop - start) / step + 1e-9) + 1;
      if (count > maxCases) throw new Error(`Too many ${key} values (max ${maxCases})`);
      values = Array.from({ length: count }, (_, i) => round(start + i * step));
    } else {
      values = expr.split(',').map((s) => s.trim());
      if (values.some((v) => !finite(v))) throw new Error(`Invalid values for ${key}`);
      values = values.map(Number);
    }
    values.forEach((v) => assertParameter(controllerType, key, v));
    values = [...new Set(values)];
    combinations *= values.length;
    if (combinations > maxCases) throw new Error(`Too many configurations (max ${maxCases})`);
    fields.push({ key, values });
  });
  let result = [{}];
  for (const { key, values } of fields) {
    result = result.flatMap((prev) => values.map((v) => ({ ...prev, [key]: v })));
  }
  return result;
}

export function makeGridPlan({ controllerType, text, runsPerCase = 1, metric = 'rmsCrossTrackError' }) {
  if (!METRIC_OPTIONS[metric]) throw new Error('Unknown metric');
  const n = Number(runsPerCase);
  if (!Number.isInteger(n) || n < 1 || n > 20) throw new Error('Runs per configuration must be 1–20');
  return {
    kind: 'grid', controllerType, metric, runsPerCase: n,
    candidates: parseGridText(controllerType, text).map((params, index) => ({
      id: `case_${String(index + 1).padStart(3, '0')}`, params,
    })),
  };
}

/** Single-parameter feedback-driven local search (NOT global or Bayesian optimization). */
export function makeAutoPlan({ controllerType, key, min, max, baseConfig = {},
  runsPerCase = 1, metric = 'rmsCrossTrackError', maxCases = 12 }) {
  const lo = assertParameter(controllerType, key, min);
  const hi = assertParameter(controllerType, key, max);
  if (hi <= lo) throw new Error('Auto-tune maximum must exceed minimum');
  if (!METRIC_OPTIONS[metric]) throw new Error('Unknown metric');
  const n = Number(runsPerCase);
  if (!Number.isInteger(n) || n < 1 || n > 20) throw new Error('Runs per configuration must be 1–20');
  const limit = Number(maxCases);
  if (!Number.isInteger(limit) || limit < 3 || limit > 64) throw new Error('Auto-tune budget must be 3–64');
  const center = Math.max(lo, Math.min(hi, finite(baseConfig[key]) ? Number(baseConfig[key]) : (lo + hi) / 2));
  return {
    kind: 'auto', controllerType, metric, runsPerCase: n, key, min: lo, max: hi,
    maxCases: limit,
    candidates: [{ id: 'case_001', params: { [key]: round(center) } }],
  };
}

function signature(params) {
  return JSON.stringify(Object.entries(params).sort(([a], [b]) => a.localeCompare(b)));
}
function usedParamValues(plan) { return new Set(plan.candidates.map((c) => signature(c.params))); }
function adaptiveNeighbors(plan, results) {
  const key = plan.key;
  const seen = usedParamValues(plan);
  const completed = results.filter((r) => r.status === 'complete' && finite(r.meanMetric));
  const ordered = [...completed].sort((a, b) => a.meanMetric - b.meanMetric);
  const best = ordered[0] || null;
  const center = best ? best.params[key] : plan.candidates[0].params[key];
  // Probe endpoints early, then progressively narrower neighborhoods around the current best.
  const width = plan.max - plan.min;
  const scale = Math.max(0, Math.floor((plan.candidates.length - 1) / 3));
  const delta = width / Math.pow(2, scale + 2);
  const options = [plan.min, plan.max, center - delta, center + delta,
    center - delta / 2, center + delta / 2];
  for (const candidate of options) {
    const value = round(Math.max(plan.min, Math.min(plan.max, candidate)));
    const params = { [key]: value };
    if (!seen.has(signature(params))) return params;
  }
  return null;
}

export function advanceAutoPlan(plan, results) {
  if (plan.kind !== 'auto') return plan;
  if (plan.candidates.length >= plan.maxCases) return plan;
  // Only propose after the newest configuration has been fully evaluated.
  const last = plan.candidates[plan.candidates.length - 1];
  if (!results.some((result) => result.id === last.id && result.status !== 'pending')) return plan;
  const next = adaptiveNeighbors(plan, results);
  if (!next) return plan;
  return {
    ...plan,
    candidates: [...plan.candidates, {
      id: `case_${String(plan.candidates.length + 1).padStart(3, '0')}`, params: next,
    }],
  };
}

export function getTrialId(report) {
  const id = report?.trialId;
  return typeof id === 'string' && id.trim() ? id.trim() : null;
}
export function evaluateTrial(report, metric, recordedTrialIds = []) {
  if (!METRIC_OPTIONS[metric]) throw new Error('Unknown metric');
  if (!report || typeof report !== 'object') throw new Error('Connect a trial_report first');
  const trialId = getTrialId(report);
  if (!trialId) throw new Error('Trial report has no trialId');
  if (recordedTrialIds.includes(trialId)) throw new Error(`Trial ${trialId} already consumed`);
  const reason = String(report.reason || report.metadata?.reason || '').toLowerCase();
  if (reason.includes('demo') || /_demo_/.test(trialId) || report.source === 'mock') {
    throw new Error('Demo/mock reports cannot be used to tune controllers');
  }
  if (report.success !== true) throw new Error('Trial is not marked as successfully completed');
  const val = report.metrics?.[metric] ?? report.summary?.metrics?.[metric];
  if (!finite(val) || Number(val) < 0) throw new Error(`${metric} is unavailable or invalid in trial report`);
  const sampleCount = report.sampleCount ?? report.metrics?.sampleCount ?? report.trajectory?.length;
  if (finite(sampleCount) && Number(sampleCount) < 2) throw new Error('Not enough samples');
  return { trialId, value: Number(val), source: 'trial_report', recordedAt: new Date().toISOString() };
}

export function summarizeSweep(plan, observations) {
  const rows = plan.candidates.map((candidate) => {
    const obs = observations.filter((o) => o.candidateId === candidate.id);
    const values = obs.filter((o) => o.outcome !== 'failed' && Number.isFinite(o.value)).map((o) => o.value);
    const attempted = obs.length;
    const finished = attempted >= plan.runsPerCase;
    const complete = finished && values.length === plan.runsPerCase;
    const meanMetric = values.length ? values.reduce((a, b) => a + b, 0) / values.length : null;
    const variance = values.length > 1 ? values.reduce((a, b) => a + (b - meanMetric) ** 2, 0) / (values.length - 1) : null;
    return {
      ...candidate, count: attempted, successfulTrials: values.length, required: plan.runsPerCase,
      meanMetric, stdMetric: variance === null ? null : Math.sqrt(variance),
      status: !finished ? 'pending' : complete ? 'complete' : 'failed',
    };
  });
  const best = rows.filter((r) => r.status === 'complete').sort((a, b) => a.meanMetric - b.meanMetric)[0] || null;
  const next = rows.find((r) => r.status === 'pending') || null;
  return {
    kind: plan.kind, controllerType: plan.controllerType, metric: plan.metric,
    runsPerCase: plan.runsPerCase, totalCases: plan.candidates.length,
    completedCases: rows.filter((r) => r.status !== 'pending').length,
    validCases: rows.filter((r) => r.status === 'complete').length,
    failedCases: rows.filter((r) => r.status === 'failed').length,
    best, next, rows,
  };
}

export function createSweepReport(plan, observations, metadata = {}) {
  return {
    schema: 'lad.parameter-sweep.v1', generatedAt: new Date().toISOString(),
    provenance: 'trial-reports-with-operator-failure-annotations',
    metadata, plan, observations,
    summary: summarizeSweep(plan, observations),
    note: 'Scores are from externally supplied trial reports; controller deployment and trial reset are not automated.',
  };
}
