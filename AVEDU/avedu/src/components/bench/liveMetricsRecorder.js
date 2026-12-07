// AVEDU/avedu/src/components/bench/liveMetricsRecorder.js

import {
  adaptCommandMessage,
  adaptCollisionMessage,
  adaptOdometryMessage,
  adaptReferencePath,
  buildTelemetrySample,
  getCurrentTimeSec,
  normalizeAngleRad,
  toNumber,
} from "./rosMessageAdapters";

import { computeCrossTrackError } from "./benchmarkMetrics";

/**
 * In-browser metrics recorder engine.
 *
 * This module is independent from React.
 * It records browser-side telemetry samples and computes controller KPIs:
 * - RMS cross-track error
 * - Maximum cross-track error
 * - RMS heading error
 * - Maximum heading error
 * - Lap time
 * - Collision count
 * - Steering smoothness
 * - Lane departures
 * - Off-road time
 */

export const RECORDER_STATUS = {
  IDLE: "idle",
  ARMED: "armed",
  RECORDING: "recording",
  COMPLETED: "completed",
};

export const DEFAULT_RECORDER_CONFIG = {
  odomTopic: "/odom",
  pathTopic: "/planned_path",
  commandTopic: "/cmd_vel",
  collisionTopic: "/collision",

  completionRadius: 0.5,
  laneWidth: 1.0,
  offRoadWidth: 2.0,

  minRecordingTimeSec: 1.0,
  minSamplesForCompletion: 5,

  maxSamples: 10000,
  sampleThrottleSec: 0.02,

  useAngularZAsSteeringFallback: true,
};

export function createRecorderConfig(config = {}) {
  return {
    ...DEFAULT_RECORDER_CONFIG,
    ...config,
  };
}

export function safeMean(values) {
  const valid = values.filter((value) => Number.isFinite(Number(value)));

  if (valid.length === 0) {
    return null;
  }

  return valid.reduce((sum, value) => sum + Number(value), 0) / valid.length;
}

export function safeRms(values) {
  const valid = values.filter((value) => Number.isFinite(Number(value)));

  if (valid.length === 0) {
    return null;
  }

  const squaredMean =
    valid.reduce((sum, value) => sum + Number(value) * Number(value), 0) /
    valid.length;

  return Math.sqrt(squaredMean);
}

export function safeMaxAbs(values) {
  const valid = values.filter((value) => Number.isFinite(Number(value)));

  if (valid.length === 0) {
    return null;
  }

  return Math.max(...valid.map((value) => Math.abs(Number(value))));
}

export function distance2D(a, b) {
  const dx = Number(a?.x) - Number(b?.x);
  const dy = Number(a?.y) - Number(b?.y);

  if (!Number.isFinite(dx) || !Number.isFinite(dy)) {
    return Infinity;
  }

  return Math.sqrt(dx * dx + dy * dy);
}

export function pathSegmentYaw(referencePath, segmentIndex) {
  if (!Array.isArray(referencePath) || referencePath.length < 2) {
    return null;
  }

  const index = Math.max(
    0,
    Math.min(Number(segmentIndex) || 0, referencePath.length - 2)
  );

  const a = referencePath[index];
  const b = referencePath[index + 1];

  return Math.atan2(Number(b.y) - Number(a.y), Number(b.x) - Number(a.x));
}

export function findNearestPathPoint(sample, referencePath) {
  if (!sample || !Array.isArray(referencePath) || referencePath.length === 0) {
    return null;
  }

  let bestPoint = null;
  let bestDistance = Infinity;
  let bestIndex = -1;

  referencePath.forEach((point, index) => {
    const d = distance2D(sample, point);

    if (d < bestDistance) {
      bestDistance = d;
      bestPoint = point;
      bestIndex = index;
    }
  });

  return {
    point: bestPoint,
    distance: bestDistance,
    index: bestIndex,
  };
}

export function computeHeadingError(sample, referencePath, closestSegmentIndex) {
  if (!sample || !Array.isArray(referencePath) || referencePath.length < 2) {
    return null;
  }

  const pathYaw = pathSegmentYaw(referencePath, closestSegmentIndex);

  if (!Number.isFinite(pathYaw)) {
    return null;
  }

  return normalizeAngleRad(toNumber(sample.yaw, 0) - pathYaw);
}

export function computeSteeringSmoothness(samples) {
  if (!Array.isArray(samples) || samples.length < 2) {
    return {
      meanAbsSteeringDelta: null,
      sumSquaredSteeringDelta: null,
    };
  }

  const steeringValues = samples
    .map((sample) => Number(sample.steering))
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

export function countRisingEdgeEvents(samples, key) {
  if (!Array.isArray(samples) || samples.length === 0) {
    return 0;
  }

  let count = 0;
  let previous = false;

  samples.forEach((sample) => {
    const current = sample?.[key] === true;

    if (current && !previous) {
      count += 1;
    }

    previous = current;
  });

  return count;
}

export function computeOffRoadTime(samples) {
  if (!Array.isArray(samples) || samples.length < 2) {
    return 0;
  }

  let offRoadTime = 0;

  for (let i = 1; i < samples.length; i += 1) {
    const previous = samples[i - 1];
    const current = samples[i];

    if (previous.offRoad === true) {
      const dt = toNumber(current.t, 0) - toNumber(previous.t, 0);

      if (Number.isFinite(dt) && dt > 0) {
        offRoadTime += dt;
      }
    }
  }

  return offRoadTime;
}

export function hasCompletedPath({
  samples,
  referencePath,
  completionRadius,
  minSamplesForCompletion,
  minRecordingTimeSec,
}) {
  if (!Array.isArray(samples) || samples.length < minSamplesForCompletion) {
    return false;
  }

  if (!Array.isArray(referencePath) || referencePath.length < 2) {
    return false;
  }

  const firstSample = samples[0];
  const lastSample = samples[samples.length - 1];
  const finishPoint = referencePath[referencePath.length - 1];

  const elapsed = toNumber(lastSample.t, 0) - toNumber(firstSample.t, 0);

  if (elapsed < minRecordingTimeSec) {
    return false;
  }

  const distanceToFinish = distance2D(lastSample, finishPoint);

  return distanceToFinish <= completionRadius;
}

export function enrichTelemetrySample(sample, referencePath, config = {}) {
  if (!sample) {
    return null;
  }

  const enriched = {
    ...sample,
  };

  if (Array.isArray(referencePath) && referencePath.length >= 2) {
    const cteResult = computeCrossTrackError(sample, referencePath);

    if (cteResult) {
      enriched.cte = cteResult.error;
      enriched.crossTrackError = cteResult.error;
      enriched.closestPathX = cteResult.closestPoint?.x ?? null;
      enriched.closestPathY = cteResult.closestPoint?.y ?? null;
      enriched.closestSegmentIndex = cteResult.closestSegmentIndex;

      const headingError = computeHeadingError(
        sample,
        referencePath,
        cteResult.closestSegmentIndex
      );

      enriched.headingError = headingError;
    }

    const nearestPoint = findNearestPathPoint(sample, referencePath);

    if (nearestPoint) {
      enriched.nearestPathIndex = nearestPoint.index;
      enriched.nearestPathDistance = nearestPoint.distance;
      enriched.referenceX = nearestPoint.point?.x ?? null;
      enriched.referenceY = nearestPoint.point?.y ?? null;
      enriched.referenceYaw = nearestPoint.point?.yaw ?? null;
    }
  }

  const laneHalfWidth = Math.max(toNumber(config.laneWidth, 1.0) / 2, 0);
  const offRoadHalfWidth = Math.max(toNumber(config.offRoadWidth, 2.0) / 2, 0);

  enriched.laneDeparture =
    Number.isFinite(Number(enriched.cte)) &&
    Math.abs(Number(enriched.cte)) > laneHalfWidth;

  enriched.offRoad =
    Number.isFinite(Number(enriched.cte)) &&
    Math.abs(Number(enriched.cte)) > offRoadHalfWidth;

  if (
    enriched.steering == null &&
    config.useAngularZAsSteeringFallback &&
    Number.isFinite(Number(enriched.angularZ))
  ) {
    enriched.steering = Number(enriched.angularZ);
  }

  return enriched;
}

export function computeLiveMetrics(samples, referencePath = [], config = {}) {
  const validSamples = Array.isArray(samples) ? samples : [];

  const cteValues = validSamples
    .map((sample) => Number(sample.cte))
    .filter((value) => Number.isFinite(value));

  const headingValues = validSamples
    .map((sample) => Number(sample.headingError))
    .filter((value) => Number.isFinite(value));

  const steeringSmoothness = computeSteeringSmoothness(validSamples);

  const firstSample = validSamples[0] || null;
  const lastSample = validSamples[validSamples.length - 1] || null;

  const lapTimeSec =
    firstSample && lastSample
      ? Math.max(0, toNumber(lastSample.t, 0) - toNumber(firstSample.t, 0))
      : null;

  const completionDetected = hasCompletedPath({
    samples: validSamples,
    referencePath,
    completionRadius: toNumber(config.completionRadius, 0.5),
    minSamplesForCompletion: toNumber(config.minSamplesForCompletion, 5),
    minRecordingTimeSec: toNumber(config.minRecordingTimeSec, 1.0),
  });

  return {
    sampleCount: validSamples.length,

    lapTimeSec,
    completionDetected,

    rmsCrossTrackError: safeRms(cteValues),
    maxCrossTrackError: safeMaxAbs(cteValues),

    rmsHeadingError: safeRms(headingValues),
    maxHeadingError: safeMaxAbs(headingValues),

    collisions: countRisingEdgeEvents(validSamples, "collision"),
    laneDepartures: countRisingEdgeEvents(validSamples, "laneDeparture"),
    offRoadEvents: countRisingEdgeEvents(validSamples, "offRoad"),
    offRoadTimeSec: computeOffRoadTime(validSamples),

    steeringSmoothness: steeringSmoothness.meanAbsSteeringDelta,
    steeringSmoothnessEnergy: steeringSmoothness.sumSquaredSteeringDelta,

    latestSample: lastSample,
  };
}

export function createTrialReport({
  trialId,
  controllerId,
  controllerName,
  controllerType,
  mapName,
  startPose,
  status,
  samples,
  referencePath,
  config,
  startedAt,
  finishedAt,
  success,
  metadata = {},
}) {
  const metrics = computeLiveMetrics(samples, referencePath, config);

  return {
    trialId,
    controllerId,
    controllerName,
    controllerType,

    mapName,
    startPose,

    status,
    success: success ?? metrics.completionDetected,

    startedAt,
    finishedAt,

    lapTimeSec: metrics.lapTimeSec,
    collisions: metrics.collisions,

    rmsCrossTrackError: metrics.rmsCrossTrackError,
    maxCrossTrackError: metrics.maxCrossTrackError,

    rmsHeadingError: metrics.rmsHeadingError,
    maxHeadingError: metrics.maxHeadingError,

    laneDepartures: metrics.laneDepartures,
    offRoadEvents: metrics.offRoadEvents,
    offRoadTimeSec: metrics.offRoadTimeSec,

    steeringSmoothness: metrics.steeringSmoothness,
    steeringSmoothnessEnergy: metrics.steeringSmoothnessEnergy,

    trajectory: samples,
    referencePath,

    metrics,
    metadata,
  };
}

export class LiveMetricsRecorder {
  constructor(config = {}) {
    this.config = createRecorderConfig(config);

    this.status = RECORDER_STATUS.IDLE;

    this.referencePath = adaptReferencePath(config.referencePath || []);

    this.latestOdometry = null;
    this.latestCommand = null;
    this.latestCollision = null;

    this.samples = [];
    this.lastSampleTimeSec = null;

    this.trialMetadata = {};
    this.startedAt = null;
    this.finishedAt = null;
    this.lastReport = null;
  }

  configure(config = {}) {
    this.config = createRecorderConfig({
      ...this.config,
      ...config,
    });

    if (config.referencePath) {
      this.setReferencePath(config.referencePath);
    }

    return this.getState();
  }

  setReferencePath(referencePath) {
    this.referencePath = adaptReferencePath(referencePath || []);
    return this.referencePath;
  }

  arm(metadata = {}) {
    this.status = RECORDER_STATUS.ARMED;
    this.trialMetadata = {
      ...this.trialMetadata,
      ...metadata,
    };

    return this.getState();
  }

  startTrial(metadata = {}) {
    this.status = RECORDER_STATUS.RECORDING;

    this.samples = [];
    this.latestOdometry = null;
    this.latestCommand = null;
    this.latestCollision = null;
    this.lastSampleTimeSec = null;
    this.lastReport = null;

    this.startedAt = new Date().toISOString();
    this.finishedAt = null;

    this.trialMetadata = {
      trialId: `trial_${Date.now()}`,
      controllerId: "",
      controllerName: "Controller",
      controllerType: "Custom",
      mapName: "",
      startPose: null,
      ...this.trialMetadata,
      ...metadata,
    };

    return this.getState();
  }

  stopTrial(options = {}) {
    this.status = RECORDER_STATUS.COMPLETED;
    this.finishedAt = new Date().toISOString();

    this.lastReport = this.buildTrialReport(options);

    return this.lastReport;
  }

  reset() {
    this.status = RECORDER_STATUS.IDLE;

    this.latestOdometry = null;
    this.latestCommand = null;
    this.latestCollision = null;

    this.samples = [];
    this.lastSampleTimeSec = null;

    this.trialMetadata = {};
    this.startedAt = null;
    this.finishedAt = null;
    this.lastReport = null;

    return this.getState();
  }

  updateOdometry(messageOrSample, options = {}) {
    const adapted =
      messageOrSample?.sourceType === "nav_msgs/Odometry" ||
      Number.isFinite(Number(messageOrSample?.x))
        ? messageOrSample
        : adaptOdometryMessage(messageOrSample, options);

    this.latestOdometry = adapted;

    if (this.status === RECORDER_STATUS.RECORDING) {
      this.recordLatestSample(options.extra || {});
    }

    return adapted;
  }

  updateCommand(messageOrCommand, options = {}) {
    const adapted =
      messageOrCommand?.sourceType ||
      Number.isFinite(Number(messageOrCommand?.speed)) ||
      Number.isFinite(Number(messageOrCommand?.steering)) ||
      Number.isFinite(Number(messageOrCommand?.angularZ))
        ? messageOrCommand
        : adaptCommandMessage(messageOrCommand, options);

    this.latestCommand = adapted;
    return adapted;
  }

  updateCollision(messageOrCollision, options = {}) {
    const adapted =
      messageOrCollision?.sourceType ||
      typeof messageOrCollision?.collision === "boolean"
        ? messageOrCollision
        : adaptCollisionMessage(messageOrCollision, options);

    this.latestCollision = adapted;
    return adapted;
  }

  recordLatestSample(extra = {}) {
    if (!this.latestOdometry) {
      return null;
    }

    const rawSample = buildTelemetrySample({
      odometry: this.latestOdometry,
      command: this.latestCommand,
      collision: this.latestCollision,
      extra,
    });

    return this.recordSample(rawSample);
  }

  recordSample(sample) {
    if (!sample) {
      return null;
    }

    const nowSec = toNumber(sample.t, getCurrentTimeSec());

    if (
      this.lastSampleTimeSec != null &&
      nowSec - this.lastSampleTimeSec < this.config.sampleThrottleSec
    ) {
      return null;
    }

    const enriched = enrichTelemetrySample(
      {
        ...sample,
        t: nowSec,
      },
      this.referencePath,
      this.config
    );

    this.samples.push(enriched);
    this.lastSampleTimeSec = nowSec;

    if (this.samples.length > this.config.maxSamples) {
      this.samples = this.samples.slice(-this.config.maxSamples);
    }

    if (
      this.status === RECORDER_STATUS.RECORDING &&
      hasCompletedPath({
        samples: this.samples,
        referencePath: this.referencePath,
        completionRadius: this.config.completionRadius,
        minSamplesForCompletion: this.config.minSamplesForCompletion,
        minRecordingTimeSec: this.config.minRecordingTimeSec,
      })
    ) {
      this.stopTrial({ success: true, reason: "completion_detected" });
    }

    return enriched;
  }

  getLiveMetrics() {
    return computeLiveMetrics(this.samples, this.referencePath, this.config);
  }

  buildTrialReport(options = {}) {
    return createTrialReport({
      trialId: this.trialMetadata.trialId,
      controllerId: this.trialMetadata.controllerId,
      controllerName: this.trialMetadata.controllerName,
      controllerType: this.trialMetadata.controllerType,
      mapName: this.trialMetadata.mapName,
      startPose: this.trialMetadata.startPose,

      status: this.status,
      samples: this.samples,
      referencePath: this.referencePath,
      config: this.config,

      startedAt: this.startedAt,
      finishedAt: this.finishedAt || new Date().toISOString(),

      success: options.success,
      metadata: {
        ...this.trialMetadata,
        stopReason: options.reason || null,
      },
    });
  }

  getState() {
    return {
      status: this.status,
      config: this.config,

      sampleCount: this.samples.length,
      referencePathCount: this.referencePath.length,

      latestOdometry: this.latestOdometry,
      latestCommand: this.latestCommand,
      latestCollision: this.latestCollision,

      metrics: this.getLiveMetrics(),

      startedAt: this.startedAt,
      finishedAt: this.finishedAt,

      trialMetadata: this.trialMetadata,
      lastReport: this.lastReport,
    };
  }

  exportJson(pretty = true) {
    const report = this.lastReport || this.buildTrialReport();

    return JSON.stringify(report, null, pretty ? 2 : 0);
  }
}

export function createLiveMetricsRecorder(config = {}) {
  return new LiveMetricsRecorder(config);
}
