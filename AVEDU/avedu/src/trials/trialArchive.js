/** L.A.D. Reproducible Trials v1 — pure, deterministic data model.
 * Persists small experiment manifests; does NOT record ROS2 data or start rosbag2.
 */
export const TRIAL_ARCHIVE_SCHEMA = 'lad.trial-archive.v1';
export const MAX_ARCHIVED_TRIALS = 200;
export const RECORDING_POLICIES = Object.freeze({
  RESULTS_ONLY: 'results_only',
  RECORD_ALL: 'record_all',
});

function finiteOrNull(value) {
  if (value === null || value === undefined || value === '') return null;
  const n = Number(value);
  return Number.isFinite(n) ? n : null;
}

function literal(v) {
  if (v === null || ['string', 'number', 'boolean'].includes(typeof v)) return v;
  return null;
}

/** Safely serialize a small user-provided metadata object; exclude huge graph/runtime data. */
function smallObject(obj, maxFields = 24) {
  if (!obj || typeof obj !== 'object' || Array.isArray(obj)) return {};
  return Object.fromEntries(Object.entries(obj).slice(0, maxFields).map(([k, v]) => [k, literal(v)]));
}

export function isDemoReport(report) {
  const id = String(report?.trialId || '').toLowerCase();
  const reason = String(report?.metadata?.stopReason || report?.metadata?.reason || report?.reason || '').toLowerCase();
  return /_demo_/.test(id) || reason.includes('demo') || report?.source === 'mock';
}

export function createTrialManifest(report, context = {}, capturedAt = new Date().toISOString()) {
  if (!report || typeof report !== 'object' || !String(report.trialId || '').trim()) {
    throw new Error('Trial report needs a nonempty trialId');
  }
  const policy = context.policy || RECORDING_POLICIES.RESULTS_ONLY;
  if (!Object.values(RECORDING_POLICIES).includes(policy)) throw new Error('Unsupported recording policy');
  const metrics = report.metrics || {};
  const numSamples = finiteOrNull(metrics.sampleCount ?? report.sampleCount ?? report.trajectory?.length);
  const isDemo = isDemoReport(report);
  const rms = finiteOrNull(metrics.rmsCrossTrackError ?? report.rmsCrossTrackError);
  const eligible = !isDemo && report.success === true && numSamples !== null && numSamples >= 2 && rms !== null;
  const sweep = context.sweep && typeof context.sweep === 'object' ? context.sweep : null;
  const configuration = sweep?.candidate?.params || context.controllerParameters || {};
  const bagStatus = policy === RECORDING_POLICIES.RESULTS_ONLY
    ? 'not_requested'
    : 'backend_not_connected';
  return {
    schema: 'lad.trial-manifest.v1', trialId: String(report.trialId).trim(),
    capturedAt,
    startedAt: report.startedAt || null, finishedAt: report.finishedAt || null,
    controller: {
      id: report.controllerId ?? null,
      name: report.controllerName ?? null,
      type: report.controllerType ?? null,
      parameters: smallObject(configuration),
      deploymentVerified: false,
    },
    environment: {
      map: report.mapName || context.mapName || null,
      startPose: report.startPose || null,
      namespace: context.namespace || null,
      gitCommit: context.gitCommit || null,
      rosDistro: context.rosDistro || null,
      randomSeed: context.randomSeed ?? null,
      referencePathPoints: Array.isArray(report.referencePath) ? report.referencePath.length : null,
      note: 'Map, seed, control deployment and TF are operator-supplied; verify before claiming reproducibility.',
    },
    source: isDemo ? 'demo' : 'reported',
    outcome: report.success === true ? 'completed' : 'incomplete_or_failed',
    eligibleForBenchmark: eligible,
    sampleCount: numSamples,
    metrics: {
      rmsCrossTrackError: rms,
      maxCrossTrackError: finiteOrNull(metrics.maxCrossTrackError ?? report.maxCrossTrackError),
      lapTimeSec: finiteOrNull(metrics.lapTimeSec ?? report.lapTimeSec),
      rmsHeadingError: finiteOrNull(metrics.rmsHeadingError ?? report.rmsHeadingError),
      collisions: finiteOrNull(metrics.collisions ?? report.collisions),
      steeringSmoothness: finiteOrNull(metrics.steeringSmoothness ?? report.steeringSmoothness),
      offRoadTimeSec: finiteOrNull(metrics.offRoadTimeSec ?? report.offRoadTimeSec),
    },
    sweep: sweep ? {
      nodeId: sweep.nodeId || null,
      caseId: sweep.candidate?.id || null,
      planKind: sweep.kind || null,
      metric: sweep.metric || null,
      parametersFrom: 'visual_candidate_unverified_on_ROS2',
    } : null,
    rosbag: {
      policy,
      status: bagStatus,
      path: null,
      topicsRequested: Array.isArray(context.bagTopics) ? context.bagTopics.filter((s) => typeof s === 'string').slice(0, 24) : [],
      note: policy === RECORDING_POLICIES.RECORD_ALL
        ? 'Recording was NOT started. A ROS2 backend is required before a bag can be produced.'
        : 'Results-only policy; no bag was requested.',
    },
    metadata: smallObject(report.metadata),
  };
}

export function createEmptyArchive() {
  return { schema: TRIAL_ARCHIVE_SCHEMA, trials: [] };
}

export function addTrialToArchive(archive, manifest, maxTrials = MAX_ARCHIVED_TRIALS) {
  const current = archive?.trials || [];
  if (!manifest?.trialId) throw new Error('Manifest needs a trialId');
  if (current.some((t) => t.trialId === manifest.trialId)) {
    return { archive: archive || createEmptyArchive(), added: false, reason: 'duplicate' };
  }
  if (current.length >= maxTrials) {
    return { archive: archive || createEmptyArchive(), added: false, reason: 'archive_full' };
  }
  return { archive: { schema: TRIAL_ARCHIVE_SCHEMA, trials: [...current, manifest] }, added: true, reason: 'added' };
}

export function readTrialArchive(storage, key) {
  try {
    const raw = storage?.getItem(key);
    if (!raw) return createEmptyArchive();
    const saved = JSON.parse(raw);
    if (saved.schema !== TRIAL_ARCHIVE_SCHEMA || !Array.isArray(saved.trials)) return createEmptyArchive();
    return { schema: TRIAL_ARCHIVE_SCHEMA, trials: saved.trials.slice(0, MAX_ARCHIVED_TRIALS) };
  } catch (_) { return createEmptyArchive(); }
}

export function saveTrialArchive(storage, key, archive) {
  if (!storage || typeof storage.setItem !== 'function') {
    return { ok: false, reason: 'local_storage_unavailable' };
  }
  try {
    storage.setItem(key, JSON.stringify(archive));
    return { ok: true };
  } catch (e) {
    return { ok: false, reason: e?.name === 'QuotaExceededError' ? 'browser_quota_exceeded' : 'storage_error' };
  }
}

export function makeArchiveExport(archive, context = {}) {
  return {
    ...archive,
    exportedAt: new Date().toISOString(),
    workspace: context.workspace || null,
    note: 'Metrics and metadata only. Not a rosbag; does not guarantee deterministic physical or simulator replay.',
  };
}

const CSV_FIELDS = ['trialId', 'startedAt', 'controller', 'outcome', 'source', 'eligibleForBenchmark',
  'rmsCrossTrackError', 'maxCrossTrackError', 'lapTimeSec', 'collisions', 'caseId', 'bagStatus'];
export function archiveToCsv(archive) {
  const quote = (v) => `"${String(v ?? '').replace(/"/g, '""')}"`;
  const rows = (archive?.trials || []).map((t) => [
    t.trialId, t.startedAt, t.controller?.type, t.outcome, t.source,
    t.eligibleForBenchmark, t.metrics?.rmsCrossTrackError, t.metrics?.maxCrossTrackError,
    t.metrics?.lapTimeSec, t.metrics?.collisions, t.sweep?.caseId, t.rosbag?.status,
  ]);
  return [CSV_FIELDS.map(quote).join(','), ...rows.map((row) => row.map(quote).join(','))].join('\n') + '\n';
}
