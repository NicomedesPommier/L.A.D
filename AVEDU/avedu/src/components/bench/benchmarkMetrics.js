// AVEDU/avedu/src/components/bench/benchmarkMetrics.js

/**
 * Controller A/B Bench metric utilities.
 *
 * This file is intentionally independent from React and Rosflow.
 * It receives reference paths and recorded trajectories, then computes
 * benchmarking metrics for controller comparison.
 */

/**
 * Compute squared distance between two 2D points.
 */
export function squaredDistance2D(a, b) {
  const dx = Number(a.x) - Number(b.x);
  const dy = Number(a.y) - Number(b.y);
  return dx * dx + dy * dy;
}

/**
 * Clamp value between min and max.
 */
export function clamp(value, min, max) {
  return Math.max(min, Math.min(max, value));
}

/**
 * Compute the closest point on a segment AB to point P.
 */
export function closestPointOnSegment(point, a, b) {
  const ax = Number(a.x);
  const ay = Number(a.y);
  const bx = Number(b.x);
  const by = Number(b.y);
  const px = Number(point.x);
  const py = Number(point.y);

  const abx = bx - ax;
  const aby = by - ay;
  const apx = px - ax;
  const apy = py - ay;

  const abLenSq = abx * abx + aby * aby;

  if (abLenSq === 0) {
    return {
      x: ax,
      y: ay,
      segmentT: 0,
    };
  }

  const t = clamp((apx * abx + apy * aby) / abLenSq, 0, 1);

  return {
    x: ax + t * abx,
    y: ay + t * aby,
    segmentT: t,
  };
}

/**
 * Compute the minimum cross-track error from a point to a polyline path.
 */
export function computeCrossTrackError(point, referencePath) {
  if (!Array.isArray(referencePath) || referencePath.length < 2) {
    return null;
  }

  let minDistanceSq = Infinity;
  let closestPoint = null;
  let closestSegmentIndex = -1;

  for (let i = 0; i < referencePath.length - 1; i += 1) {
    const candidate = closestPointOnSegment(
      point,
      referencePath[i],
      referencePath[i + 1]
    );

    const distanceSq = squaredDistance2D(point, candidate);

    if (distanceSq < minDistanceSq) {
      minDistanceSq = distanceSq;
      closestPoint = candidate;
      closestSegmentIndex = i;
    }
  }

  return {
    error: Math.sqrt(minDistanceSq),
    closestPoint,
    closestSegmentIndex,
  };
}

/**
 * Compute RMS and maximum cross-track error for a trajectory.
 */
export function computeCrossTrackMetrics(trajectory, referencePath) {
  if (!Array.isArray(trajectory) || trajectory.length === 0) {
    return {
      rmsCrossTrackError: null,
      maxCrossTrackError: null,
      crossTrackSamples: [],
    };
  }

  const samples = trajectory
    .map((point) => {
      const result = computeCrossTrackError(point, referencePath);

      if (!result) {
        return null;
      }

      return {
        t: point.t,
        x: point.x,
        y: point.y,
        cte: result.error,
        closestPoint: result.closestPoint,
        closestSegmentIndex: result.closestSegmentIndex,
      };
    })
    .filter(Boolean);

  if (samples.length === 0) {
    return {
      rmsCrossTrackError: null,
      maxCrossTrackError: null,
      crossTrackSamples: [],
    };
  }

  const squaredSum = samples.reduce((sum, sample) => {
    return sum + sample.cte * sample.cte;
  }, 0);

  const maxCrossTrackError = samples.reduce((maxValue, sample) => {
    return Math.max(maxValue, Math.abs(sample.cte));
  }, 0);

  return {
    rmsCrossTrackError: Math.sqrt(squaredSum / samples.length),
    maxCrossTrackError,
    crossTrackSamples: samples,
  };
}

/**
 * Compute lap time from trajectory timestamps.
 */
export function computeLapTime(trajectory) {
  if (!Array.isArray(trajectory) || trajectory.length < 2) {
    return null;
  }

  const first = trajectory[0];
  const last = trajectory[trajectory.length - 1];

  const startTime = Number(first.t);
  const endTime = Number(last.t);

  if (!Number.isFinite(startTime) || !Number.isFinite(endTime)) {
    return null;
  }

  return Math.max(0, endTime - startTime);
}

/**
 * Count collisions from trajectory samples.
 *
 * Expected supported formats:
 * - point.collision === true
 * - point.collided === true
 * - point.collisionCount as numeric cumulative count
 */
export function computeCollisions(trajectory) {
  if (!Array.isArray(trajectory) || trajectory.length === 0) {
    return 0;
  }

  const lastPoint = trajectory[trajectory.length - 1];

  if (Number.isFinite(Number(lastPoint.collisionCount))) {
    return Number(lastPoint.collisionCount);
  }

  return trajectory.reduce((count, point) => {
    return count + (point.collision === true || point.collided === true ? 1 : 0);
  }, 0);
}

/**
 * Compute steering smoothness.
 *
 * Lower is smoother.
 * Uses mean absolute steering delta and squared steering delta.
 */
export function computeSteeringSmoothness(trajectory) {
  if (!Array.isArray(trajectory) || trajectory.length < 2) {
    return {
      meanAbsSteeringDelta: null,
      sumSquaredSteeringDelta: null,
    };
  }

  const steeringValues = trajectory
    .map((point) => Number(point.steering))
    .filter((value) => Number.isFinite(value));

  if (steeringValues.length < 2) {
    return {
      meanAbsSteeringDelta: null,
      sumSquaredSteeringDelta: null,
    };
  }

  let absDeltaSum = 0;
  let squaredDeltaSum = 0;

  for (let i = 1; i < steeringValues.length; i += 1) {
    const delta = steeringValues[i] - steeringValues[i - 1];
    absDeltaSum += Math.abs(delta);
    squaredDeltaSum += delta * delta;
  }

  return {
    meanAbsSteeringDelta: absDeltaSum / (steeringValues.length - 1),
    sumSquaredSteeringDelta: squaredDeltaSum,
  };
}

/**
 * Compute all metrics for one controller trial.
 */
export function computeTrialMetrics(trial, referencePath) {
  const trajectory = trial?.trajectory || [];

  const crossTrackMetrics = computeCrossTrackMetrics(
    trajectory,
    referencePath
  );

  const steeringSmoothness = computeSteeringSmoothness(trajectory);

  return {
    trialId: trial?.trialId ?? null,
    controllerId: trial?.controllerId ?? null,
    controllerName: trial?.controllerName ?? "Unnamed controller",
    controllerType: trial?.controllerType ?? "custom",
    success: trial?.success ?? true,

    lapTimeSec: computeLapTime(trajectory),
    collisions: computeCollisions(trajectory),

    rmsCrossTrackError: crossTrackMetrics.rmsCrossTrackError,
    maxCrossTrackError: crossTrackMetrics.maxCrossTrackError,

    steeringSmoothness: steeringSmoothness.meanAbsSteeringDelta,
    steeringSmoothnessEnergy: steeringSmoothness.sumSquaredSteeringDelta,

    crossTrackSamples: crossTrackMetrics.crossTrackSamples,
    trajectory,
  };
}

/**
 * Aggregate metrics across N trials for the same controller.
 */
export function aggregateControllerTrials(trialMetrics) {
  if (!Array.isArray(trialMetrics) || trialMetrics.length === 0) {
    return null;
  }

  const first = trialMetrics[0];

  const validNumbers = (key) =>
    trialMetrics
      .map((trial) => Number(trial[key]))
      .filter((value) => Number.isFinite(value));

  const mean = (values) => {
    if (values.length === 0) return null;
    return values.reduce((sum, value) => sum + value, 0) / values.length;
  };

  const max = (values) => {
    if (values.length === 0) return null;
    return Math.max(...values);
  };

  const sum = (values) => {
    return values.reduce((acc, value) => acc + value, 0);
  };

  const lapTimes = validNumbers("lapTimeSec");
  const rmsErrors = validNumbers("rmsCrossTrackError");
  const maxErrors = validNumbers("maxCrossTrackError");
  const collisions = validNumbers("collisions");
  const steeringSmoothness = validNumbers("steeringSmoothness");

  return {
    controllerId: first.controllerId,
    controllerName: first.controllerName,
    controllerType: first.controllerType,

    trials: trialMetrics.length,
    successRate:
      trialMetrics.filter((trial) => trial.success === true).length /
      trialMetrics.length,

    meanLapTimeSec: mean(lapTimes),
    meanRmsCrossTrackError: mean(rmsErrors),
    maxCrossTrackError: max(maxErrors),
    totalCollisions: sum(collisions),
    meanSteeringSmoothness: mean(steeringSmoothness),

    trialMetrics,
  };
}

/**
 * Normalize lower-is-better metrics to [0, 1].
 */
export function normalizeLowerIsBetter(value, minValue, maxValue) {
  if (!Number.isFinite(value)) return 1;
  if (!Number.isFinite(minValue)) return 1;
  if (!Number.isFinite(maxValue)) return 1;
  if (maxValue === minValue) return 0;

  return clamp((value - minValue) / (maxValue - minValue), 0, 1);
}

/**
 * Rank controllers using a weighted normalized score.
 *
 * Lower score is better.
 */
export function rankControllers(controllerSummaries, weights = {}) {
  if (!Array.isArray(controllerSummaries) || controllerSummaries.length === 0) {
    return [];
  }

  const metricWeights = {
    rmsCrossTrackError: weights.rmsCrossTrackError ?? 0.35,
    maxCrossTrackError: weights.maxCrossTrackError ?? 0.20,
    lapTime: weights.lapTime ?? 0.20,
    collisions: weights.collisions ?? 0.15,
    steeringSmoothness: weights.steeringSmoothness ?? 0.10,
  };

  const getValues = (key) =>
    controllerSummaries
      .map((summary) => Number(summary[key]))
      .filter((value) => Number.isFinite(value));

  const ranges = {
    meanRmsCrossTrackError: getValues("meanRmsCrossTrackError"),
    maxCrossTrackError: getValues("maxCrossTrackError"),
    meanLapTimeSec: getValues("meanLapTimeSec"),
    totalCollisions: getValues("totalCollisions"),
    meanSteeringSmoothness: getValues("meanSteeringSmoothness"),
  };

  const minMax = (values) => ({
    min: values.length > 0 ? Math.min(...values) : null,
    max: values.length > 0 ? Math.max(...values) : null,
  });

  const r = {
    rms: minMax(ranges.meanRmsCrossTrackError),
    maxCte: minMax(ranges.maxCrossTrackError),
    lap: minMax(ranges.meanLapTimeSec),
    collisions: minMax(ranges.totalCollisions),
    smoothness: minMax(ranges.meanSteeringSmoothness),
  };

  return controllerSummaries
    .map((summary) => {
      const normalizedRms = normalizeLowerIsBetter(
        Number(summary.meanRmsCrossTrackError),
        r.rms.min,
        r.rms.max
      );

      const normalizedMaxCte = normalizeLowerIsBetter(
        Number(summary.maxCrossTrackError),
        r.maxCte.min,
        r.maxCte.max
      );

      const normalizedLapTime = normalizeLowerIsBetter(
        Number(summary.meanLapTimeSec),
        r.lap.min,
        r.lap.max
      );

      const normalizedCollisions = normalizeLowerIsBetter(
        Number(summary.totalCollisions),
        r.collisions.min,
        r.collisions.max
      );

      const normalizedSmoothness = normalizeLowerIsBetter(
        Number(summary.meanSteeringSmoothness),
        r.smoothness.min,
        r.smoothness.max
      );

      const score =
        metricWeights.rmsCrossTrackError * normalizedRms +
        metricWeights.maxCrossTrackError * normalizedMaxCte +
        metricWeights.lapTime * normalizedLapTime +
        metricWeights.collisions * normalizedCollisions +
        metricWeights.steeringSmoothness * normalizedSmoothness;

      return {
        ...summary,
        score,
        normalizedMetrics: {
          rmsCrossTrackError: normalizedRms,
          maxCrossTrackError: normalizedMaxCte,
          lapTime: normalizedLapTime,
          collisions: normalizedCollisions,
          steeringSmoothness: normalizedSmoothness,
        },
      };
    })
    .sort((a, b) => a.score - b.score)
    .map((summary, index) => ({
      ...summary,
      rank: index + 1,
    }));
}

/**
 * Compute a full benchmark report from raw trials.
 */
export function computeBenchmarkReport({
  benchmarkId,
  referencePath,
  trials,
  startedAt,
  finishedAt,
  weights,
}) {
  const t0 = performance.now();

  const trialMetrics = (trials || []).map((trial) =>
    computeTrialMetrics(trial, referencePath)
  );

  const grouped = trialMetrics.reduce((acc, trial) => {
    const key = trial.controllerId || trial.controllerName;

    if (!acc[key]) {
      acc[key] = [];
    }

    acc[key].push(trial);
    return acc;
  }, {});

  const controllerSummaries = Object.values(grouped)
    .map((group) => aggregateControllerTrials(group))
    .filter(Boolean);

  const rankedControllers = rankControllers(controllerSummaries, weights);

  const t1 = performance.now();

  return {
    benchmarkId: benchmarkId ?? `bench_${Date.now()}`,
    startedAt: startedAt ?? null,
    finishedAt: finishedAt ?? null,

    referencePath,
    trials: trialMetrics,
    controllers: rankedControllers,

    timeToRankControllersMs: t1 - t0,
  };
}
