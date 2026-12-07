import {
  createTrialManifest, isDemoReport, createEmptyArchive, addTrialToArchive,
  readTrialArchive, saveTrialArchive, archiveToCsv, RECORDING_POLICIES,
} from './trialArchive';

const report = (id = 'trial_1', extra = {}) => ({
  trialId: id, success: true, controllerType: 'Pure Pursuit',
  metrics: { sampleCount: 80, rmsCrossTrackError: 0.12, collisions: 0, lapTimeSec: 12 },
  trajectory: Array.from({ length: 80 }, (_, i) => ({ x: i, y: 0 })),
  referencePath: [{ x: 0, y: 0 }, { x: 2, y: 2 }],
  ...extra,
});

test('keeps key metrics and drops large raw trajectory', () => {
  const m = createTrialManifest(report());
  expect(m.trialId).toBe('trial_1');
  expect(m.metrics.rmsCrossTrackError).toBe(0.12);
  expect(m.sampleCount).toBe(80);
  expect(m.trajectory).toBeUndefined();
  expect(m.environment.referencePathPoints).toBe(2);
  expect(m.eligibleForBenchmark).toBe(true);
});

test('results only never claims a rosbag exists', () => {
  const m = createTrialManifest(report());
  expect(m.rosbag.status).toBe('not_requested');
  expect(m.rosbag.path).toBeNull();
});

test('record all reports a backend blocker rather than faking a saved rosbag', () => {
  const m = createTrialManifest(report(), { policy: RECORDING_POLICIES.RECORD_ALL });
  expect(m.rosbag.status).toBe('backend_not_connected');
  expect(m.rosbag.path).toBeNull();
});

test('demo runs are archived but never eligible for scientific ranking', () => {
  const m = createTrialManifest(report('trial_demo_14', { metadata: { stopReason: 'demo_samples' } }));
  expect(isDemoReport(report('trial_demo_14'))).toBe(true);
  expect(m.eligibleForBenchmark).toBe(false);
  expect(m.source).toBe('demo');
});

test('failed runs are retained without eligibility', () => {
  const m = createTrialManifest(report('trial_2', { success: false }));
  expect(m.outcome).toBe('incomplete_or_failed');
  expect(m.eligibleForBenchmark).toBe(false);
});

test('duplicate trial IDs do not create multiple records', () => {
  const manifest = createTrialManifest(report());
  const first = addTrialToArchive(createEmptyArchive(), manifest);
  const second = addTrialToArchive(first.archive, manifest);
  expect(first.added).toBe(true);
  expect(second.added).toBe(false);
  expect(second.reason).toBe('duplicate');
  expect(second.archive.trials).toHaveLength(1);
});

test('full archive does not silently discard old trials', () => {
  const first = addTrialToArchive(createEmptyArchive(), createTrialManifest(report()), 1);
  const second = addTrialToArchive(first.archive, createTrialManifest(report('trial_2')), 1);
  expect(second.reason).toBe('archive_full');
  expect(second.archive.trials[0].trialId).toBe('trial_1');
});

test('captures visual parameter context without claiming ROS deployment', () => {
  const m = createTrialManifest(report(), {
    sweep: { nodeId: 's1', kind: 'grid', metric: 'rmsCrossTrackError',
      candidate: { id: 'case_001', params: { lookahead: 0.6 } } },
  });
  expect(m.controller.parameters.lookahead).toBe(0.6);
  expect(m.controller.deploymentVerified).toBe(false);
  expect(m.sweep.caseId).toBe('case_001');
});

test('handles missing or null metrics without false zeros', () => {
  const m = createTrialManifest(report('trial_2', { metrics: { sampleCount: 1, rmsCrossTrackError: null } }));
  expect(m.metrics.rmsCrossTrackError).toBeNull();
  expect(m.eligibleForBenchmark).toBe(false);
});

test('round-trips browser storage of compact archive', () => {
  const memory = new Map();
  const storage = { getItem: (key) => memory.get(key) || null, setItem: (key, value) => memory.set(key, value) };
  const archive = addTrialToArchive(createEmptyArchive(), createTrialManifest(report())).archive;
  expect(saveTrialArchive(storage, 'trial-key', archive)).toEqual({ ok: true });
  expect(readTrialArchive(storage, 'trial-key').trials[0].trialId).toBe('trial_1');
});

test('reports local storage quota errors', () => {
  const storage = { setItem: () => { const e = new Error('quota'); e.name = 'QuotaExceededError'; throw e; } };
  expect(saveTrialArchive(storage, 'k', createEmptyArchive())).toEqual({ ok: false, reason: 'browser_quota_exceeded' });
});

test('CSV escapes trial IDs instead of corrupting columns', () => {
  const m = createTrialManifest(report('run,"A"'));
  const csv = archiveToCsv({ trials: [m] });
  expect(csv).toContain('"run,""A"""');
});

test('invalid policy and missing trialId fail closed', () => {
  expect(() => createTrialManifest({ success: true })).toThrow(/trialId/);
  expect(() => createTrialManifest(report(), { policy: 'pretend_saved' })).toThrow(/policy/);
});
