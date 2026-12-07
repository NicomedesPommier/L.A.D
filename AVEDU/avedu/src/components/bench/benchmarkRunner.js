// AVEDU/avedu/src/components/bench/benchmarkRunner.js

import { computeBenchmarkReport } from "./benchmarkMetrics";

/**
 * Controller A/B Bench runner.
 *
 * This first version provides a deterministic mock/simulation runner.
 * It is useful for validating the metric pipeline, scoreboard, and
 * trajectory overlay before connecting the feature to the real simulator.
 */

export const DEFAULT_CONTROLLER_TYPES = {
  PID: "PID",
  PURE_PURSUIT: "Pure Pursuit",
  STANLEY: "Stanley",
  CUSTOM: "Custom",
};

export const DEFAULT_BENCHMARK_WEIGHTS = {
  rmsCrossTrackError: 0.35,
  maxCrossTrackError: 0.20,
  lapTime: 0.20,
  collisions: 0.15,
  steeringSmoothness: 0.10,
};

export function createDefaultReferencePath() {
  return [
    { x: 0, y: 0 },
    { x: 4, y: 0 },
    { x: 7, y: 2 },
    { x: 7, y: 5 },
    { x: 4, y: 7 },
    { x: 0, y: 7 },
    { x: -2, y: 4 },
    { x: 0, y: 0 },
  ];
}

export function hashStringToSeed(input) {
  const str = String(input ?? "controller-ab-bench");
  let hash = 2166136261;

  for (let i = 0; i < str.length; i += 1) {
    hash ^= str.charCodeAt(i);
    hash = Math.imul(hash, 16777619);
  }

  return hash >>> 0;
}

export function createSeededRandom(seedInput) {
  let seed =
    typeof seedInput === "number"
      ? seedInput >>> 0
      : hashStringToSeed(seedInput);

  return function seededRandom() {
    seed += 0x6d2b79f5;
    let t = seed;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function randomNormal(random) {
  const u1 = Math.max(random(), 1e-9);
  const u2 = Math.max(random(), 1e-9);
  return Math.sqrt(-2.0 * Math.log(u1)) * Math.cos(2.0 * Math.PI * u2);
}

export function distance2D(a, b) {
  const dx = Number(b.x) - Number(a.x);
  const dy = Number(b.y) - Number(a.y);
  return Math.sqrt(dx * dx + dy * dy);
}

export function computePathSegments(referencePath) {
  const segments = [];
  let totalLength = 0;

  for (let i = 0; i < referencePath.length - 1; i += 1) {
    const start = referencePath[i];
    const end = referencePath[i + 1];
    const length = distance2D(start, end);

    segments.push({
      start,
      end,
      length,
      cumulativeStart: totalLength,
      cumulativeEnd: totalLength + length,
    });

    totalLength += length;
  }

  return {
    segments,
    totalLength,
  };
}

export function samplePathAtDistance(referencePath, distanceAlongPath) {
  const { segments, totalLength } = computePathSegments(referencePath);

  if (segments.length === 0 || totalLength <= 0) {
    return {
      x: 0,
      y: 0,
      yaw: 0,
      segmentIndex: -1,
    };
  }

  const wrappedDistance =
    ((distanceAlongPath % totalLength) + totalLength) % totalLength;

  const segment =
    segments.find(
      (candidate) =>
        wrappedDistance >= candidate.cumulativeStart &&
        wrappedDistance <= candidate.cumulativeEnd
    ) || segments[segments.length - 1];

  const localDistance = wrappedDistance - segment.cumulativeStart;
  const ratio = segment.length > 0 ? localDistance / segment.length : 0;

  const x =
    Number(segment.start.x) +
    ratio * (Number(segment.end.x) - Number(segment.start.x));
  const y =
    Number(segment.start.y) +
    ratio * (Number(segment.end.y) - Number(segment.start.y));

  const yaw = Math.atan2(
    Number(segment.end.y) - Number(segment.start.y),
    Number(segment.end.x) - Number(segment.start.x)
  );

  return {
    x,
    y,
    yaw,
    segmentIndex: segments.indexOf(segment),
  };
}

export function controllerProfile(controllerType) {
  const normalized = String(controllerType || "")
    .toLowerCase()
    .replaceAll("_", " ")
    .trim();

  if (normalized.includes("stanley")) {
    return {
      type: DEFAULT_CONTROLLER_TYPES.STANLEY,
      baseLapTimeSec: 39,
      crossTrackNoise: 0.11,
      maxDisturbance: 0.18,
      steeringNoise: 0.040,
      steeringGain: 0.85,
      collisionProbability: 0.015,
      successProbability: 0.98,
    };
  }

  if (normalized.includes("pure")) {
    return {
      type: DEFAULT_CONTROLLER_TYPES.PURE_PURSUIT,
      baseLapTimeSec: 41,
      crossTrackNoise: 0.15,
      maxDisturbance: 0.24,
      steeringNoise: 0.035,
      steeringGain: 0.70,
      collisionProbability: 0.025,
      successProbability: 0.96,
    };
  }

  if (normalized.includes("pid")) {
    return {
      type: DEFAULT_CONTROLLER_TYPES.PID,
      baseLapTimeSec: 45,
      crossTrackNoise: 0.22,
      maxDisturbance: 0.35,
      steeringNoise: 0.060,
      steeringGain: 1.10,
      collisionProbability: 0.060,
      successProbability: 0.92,
    };
  }

  return {
    type: DEFAULT_CONTROLLER_TYPES.CUSTOM,
    baseLapTimeSec: 43,
    crossTrackNoise: 0.20,
    maxDisturbance: 0.30,
    steeringNoise: 0.050,
    steeringGain: 0.95,
    collisionProbability: 0.040,
    successProbability: 0.94,
  };
}

export function normalizeControllerCandidate(candidate, index = 0) {
  const controllerType =
    candidate?.controllerType ||
    candidate?.type ||
    DEFAULT_CONTROLLER_TYPES.CUSTOM;

  const profile = controllerProfile(controllerType);

  return {
    controllerId: candidate?.controllerId || candidate?.id || `controller_${index + 1}`,
    controllerName:
      candidate?.controllerName ||
      candidate?.name ||
      `${profile.type} ${index + 1}`,
    controllerType: profile.type,
    enabled: candidate?.enabled !== false,
    sourceNodeId: candidate?.sourceNodeId || null,
    config: candidate?.config || {},
  };
}

export function generateMockTrajectory({
  referencePath,
  controller,
  trialIndex = 0,
  seed = "controller-ab-bench",
  sampleDtSec = 0.1,
}) {
  const random = createSeededRandom(
    `${seed}_${controller.controllerId}_${trialIndex}`
  );

  const profile = controllerProfile(controller.controllerType);
  const { totalLength } = computePathSegments(referencePath);

  const lapJitter = 1 + randomNormal(random) * 0.035;
  const lapTimeSec = Math.max(10, profile.baseLapTimeSec * lapJitter);
  const samples = Math.max(2, Math.ceil(lapTimeSec / sampleDtSec));

  const hasCollision = random() < profile.collisionProbability;
  const collisionSample = hasCollision
    ? Math.floor(random() * Math.max(samples - 1, 1))
    : -1;

  const success = random() < profile.successProbability && !hasCollision;
  const trajectory = [];

  let collisionCount = 0;

  for (let i = 0; i <= samples; i += 1) {
    const t = Math.min(i * sampleDtSec, lapTimeSec);
    const progress = t / lapTimeSec;
    const distanceAlongPath = progress * totalLength;

    const pathSample = samplePathAtDistance(referencePath, distanceAlongPath);

    const lateralDirection = pathSample.yaw + Math.PI / 2;
    const baseOscillation =
      Math.sin(progress * Math.PI * 4 + trialIndex * 0.7) *
      profile.maxDisturbance;

    const noise = randomNormal(random) * profile.crossTrackNoise;
    const lateralError = baseOscillation + noise;

    const x = pathSample.x + Math.cos(lateralDirection) * lateralError;
    const y = pathSample.y + Math.sin(lateralDirection) * lateralError;

    const steering =
      profile.steeringGain * Math.sin(progress * Math.PI * 6) +
      randomNormal(random) * profile.steeringNoise;

    if (i === collisionSample) {
      collisionCount += 1;
    }

    trajectory.push({
      t,
      x,
      y,
      yaw: pathSample.yaw,
      steering,
      speed: totalLength / lapTimeSec,
      collision: i === collisionSample,
      collisionCount,
    });
  }

  return {
    trialId: `${controller.controllerId}_trial_${trialIndex + 1}`,
    controllerId: controller.controllerId,
    controllerName: controller.controllerName,
    controllerType: controller.controllerType,
    trialIndex,
    success,
    trajectory,
  };
}

export function generateMockTrials({
  controllers,
  referencePath,
  trialsPerController = 3,
  seed = "controller-ab-bench",
  sampleDtSec = 0.1,
}) {
  const enabledControllers = (controllers || [])
    .map(normalizeControllerCandidate)
    .filter((controller) => controller.enabled);

  const trials = [];

  enabledControllers.forEach((controller) => {
    for (let trialIndex = 0; trialIndex < trialsPerController; trialIndex += 1) {
      trials.push(
        generateMockTrajectory({
          referencePath,
          controller,
          trialIndex,
          seed,
          sampleDtSec,
        })
      );
    }
  });

  return trials;
}

export function createDefaultControllerCandidates() {
  return [
    {
      controllerId: "pid_baseline",
      controllerName: "PID baseline",
      controllerType: DEFAULT_CONTROLLER_TYPES.PID,
    },
    {
      controllerId: "pure_pursuit",
      controllerName: "Pure Pursuit",
      controllerType: DEFAULT_CONTROLLER_TYPES.PURE_PURSUIT,
    },
    {
      controllerId: "stanley",
      controllerName: "Stanley",
      controllerType: DEFAULT_CONTROLLER_TYPES.STANLEY,
    },
  ];
}

export function runMockControllerBenchmark({
  benchmarkId = `controller_ab_bench_${Date.now()}`,
  controllers = createDefaultControllerCandidates(),
  referencePath = createDefaultReferencePath(),
  trialsPerController = 3,
  seed = "controller-ab-bench",
  sampleDtSec = 0.1,
  weights = DEFAULT_BENCHMARK_WEIGHTS,
} = {}) {
  const startedAt = new Date().toISOString();
  const rankingStart = performance.now();

  const trials = generateMockTrials({
    controllers,
    referencePath,
    trialsPerController,
    seed,
    sampleDtSec,
  });

  const report = computeBenchmarkReport({
    benchmarkId,
    referencePath,
    trials,
    startedAt,
    finishedAt: new Date().toISOString(),
    weights,
  });

  const rankingEnd = performance.now();

  return {
    ...report,
    timeToRankControllersMs: rankingEnd - rankingStart,
    mode: "mock",
    config: {
      trialsPerController,
      seed,
      sampleDtSec,
      weights,
    },
  };
}

/**
 * Placeholder for future real simulator integration.
 *
 * Later this function should:
 * 1. Reset simulator to same map and start pose.
 * 2. Attach one controller at a time.
 * 3. Run N trials.
 * 4. Record trajectory, steering, collision events, and completion time.
 * 5. Return the same trial format used by computeBenchmarkReport().
 */
export async function runRealControllerBenchmark() {
  throw new Error(
    "runRealControllerBenchmark is not implemented yet. Use runMockControllerBenchmark for the MVP."
  );
}
