import {
  parseGridText, makeGridPlan, makeAutoPlan, advanceAutoPlan, evaluateTrial,
  summarizeSweep, createSweepReport,
} from './parameterSweepEngine';

test('grid: Cartesian PID combinations', () => {
  const cases = parseGridText('pidController', 'kp=0.5,1\nki=0,0.1\nkd=0');
  expect(cases).toHaveLength(4);
  expect(cases[0]).toEqual({ kp: 0.5, ki: 0, kd: 0 });
  expect(cases[3]).toEqual({ kp: 1, ki: 0.1, kd: 0 });
});

test('grid: colon ranges include floating-point endpoint', () => {
  expect(parseGridText('purePursuit', 'lookahead=0.2:0.6:0.2')).toEqual([
    { lookahead: 0.2 }, { lookahead: 0.4 }, { lookahead: 0.6 },
  ]);
});

test('grid: rejects oversized, duplicate and unsupported parameters', () => {
  expect(() => parseGridText('pidController', 'kp=0:100:0.1')).toThrow(/Too many/);
  expect(() => parseGridText('pidController', 'kp=1\nkp=2')).toThrow(/Repeated/);
  expect(() => parseGridText('pidController', 'lookahead=1')).toThrow(/Unsupported/);
  expect(() => parseGridText('stanleyController', 'softeningTerm=0')).toThrow(/between/);
});

test('grid: rejects malformed step and non-finite values', () => {
  expect(() => parseGridText('purePursuit', 'lookahead=1:0:-1')).toThrow(/positive step/);
  expect(() => parseGridText('purePursuit', 'lookahead=NaN')).toThrow(/Invalid values/);
});

test('plan: validates runs and metrics', () => {
  expect(() => makeGridPlan({ controllerType: 'pidController', text: 'kp=1', runsPerCase: 0 })).toThrow(/1–20/);
  expect(() => makeGridPlan({ controllerType: 'pidController', text: 'kp=1', metric: 'fictional' })).toThrow(/Unknown metric/);
});

const report = (trialId, value, extra = {}) => ({
  trialId, success: true, metrics: { rmsCrossTrackError: value },
  trajectory: [{ x: 0 }, { x: 1 }], ...extra,
});

test('evaluation: accepts successful non-demo reports', () => {
  expect(evaluateTrial(report('trial_01', 0.3), 'rmsCrossTrackError')).toMatchObject({ trialId: 'trial_01', value: 0.3 });
});

test('evaluation: rejects duplicate, demo, mock, missing metric and incomplete trials', () => {
  expect(() => evaluateTrial(report('trial_01', 0.3), 'rmsCrossTrackError', ['trial_01'])).toThrow(/already consumed/);
  expect(() => evaluateTrial(report('node_demo_1', 0.3), 'rmsCrossTrackError')).toThrow(/Demo/);
  expect(() => evaluateTrial(report('trial1', 0.3, { source: 'mock' }), 'rmsCrossTrackError')).toThrow(/Demo/);
  expect(() => evaluateTrial(report('trial1', 0.3, { success: false }), 'rmsCrossTrackError')).toThrow(/not marked/);
  expect(() => evaluateTrial(report('trial1', null), 'rmsCrossTrackError')).toThrow(/unavailable/);
  expect(() => evaluateTrial(report('trial1', 0.3, { trajectory: [] }), 'rmsCrossTrackError')).toThrow(/Not enough/);
});

test('summary: ranks completed candidate by mean, ignores incomplete', () => {
  const plan = makeGridPlan({ controllerType: 'pidController', text: 'kp=1,2,3', runsPerCase: 2 });
  const obs = [
    { candidateId: 'case_001', trialId: 't1', value: 0.3 },
    { candidateId: 'case_001', trialId: 't2', value: 0.5 },
    { candidateId: 'case_002', trialId: 't3', value: 0.1 },
  ];
  const s = summarizeSweep(plan, obs);
  expect(s.best.id).toBe('case_001');
  expect(s.best.meanMetric).toBeCloseTo(0.4);
  expect(s.next.id).toBe('case_002');
});

test('summary: failed trial consumes budget and cannot win', () => {
  const plan = makeGridPlan({ controllerType: 'pidController', text: 'kp=1,2', runsPerCase: 2 });
  const obs = [
    { candidateId: 'case_001', value: 0.1 },
    { candidateId: 'case_001', value: null, outcome: 'failed' },
  ];
  const s = summarizeSweep(plan, obs);
  expect(s.failedCases).toBe(1);
  expect(s.best).toBeNull();
  expect(s.next.id).toBe('case_002');
});

test('adaptive: suggests new configuration after completed prior case', () => {
  const p = makeAutoPlan({ controllerType: 'purePursuit', key: 'lookahead', min: 0.2,
    max: 2, baseConfig: { lookahead: '0.6' }, maxCases: 5 });
  expect(p.candidates[0].params).toEqual({ lookahead: 0.6 });
  const unchanged = advanceAutoPlan(p, summarizeSweep(p, []).rows);
  expect(unchanged).toBe(p);
  const next = advanceAutoPlan(p, summarizeSweep(p, [{ candidateId: 'case_001', value: 0.5 }]).rows);
  expect(next.candidates).toHaveLength(2);
  expect(next.candidates[1].params.lookahead).toBe(0.2);
});

test('adaptive: respects budget and constraints', () => {
  expect(() => makeAutoPlan({ controllerType: 'stanleyController', key: 'stanleyGain', min: 3, max: 1 })).toThrow(/exceed/);
  expect(() => makeAutoPlan({ controllerType: 'pidController', key: 'kp', min: 0, max: 1, maxCases: 65 })).toThrow(/3–64/);
  let p = makeAutoPlan({ controllerType: 'pidController', key: 'kp', min: 0, max: 3, maxCases: 4 });
  let obs = [];
  for (let i = 0; i < 6; i++) {
    const last = p.candidates[p.candidates.length - 1];
    obs.push({ candidateId: last.id, value: 1 / (i + 1) });
    p = advanceAutoPlan(p, summarizeSweep(p, obs).rows);
  }
  expect(p.candidates.length).toBeLessThanOrEqual(4);
});

test('export: retains provenance, plan and recorded data', () => {
  const plan = makeGridPlan({ controllerType: 'pidController', text: 'kp=1' });
  const r = createSweepReport(plan, [{ candidateId: 'case_001', trialId: 't1', value: 0.2 }]);
  expect(r.schema).toBe('lad.parameter-sweep.v1');
  expect(r.provenance).toBe('trial-reports-with-operator-failure-annotations');
  expect(r.summary.best.meanMetric).toBeCloseTo(0.2);
});
