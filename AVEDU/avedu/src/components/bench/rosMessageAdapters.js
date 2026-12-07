// AVEDU/avedu/src/components/bench/rosMessageAdapters.js

/**
 * ROS message adapters for the In-browser Metrics Recorder.
 *
 * This file normalizes ROS / rosbridge messages into simple JavaScript objects
 * that can be consumed by liveMetricsRecorder.js and Controller A/B Bench.
 *
 * The functions are intentionally independent from React.
 */

// -----------------------------------------------------------------------------
// Generic helpers
// -----------------------------------------------------------------------------

export function isFiniteNumber(value) {
  return Number.isFinite(Number(value));
}

export function toNumber(value, fallback = 0) {
  const number = Number(value);
  return Number.isFinite(number) ? number : fallback;
}

export function normalizeAngleRad(angle) {
  let value = Number(angle);

  if (!Number.isFinite(value)) {
    return 0;
  }

  while (value > Math.PI) value -= 2 * Math.PI;
  while (value < -Math.PI) value += 2 * Math.PI;

  return value;
}

export function getNestedValue(object, path, fallback = undefined) {
  if (!object || !path) {
    return fallback;
  }

  const parts = String(path).split(".");
  let current = object;

  for (const part of parts) {
    if (current == null || !(part in current)) {
      return fallback;
    }

    current = current[part];
  }

  return current ?? fallback;
}

export function getCurrentTimeSec() {
  if (typeof performance !== "undefined" && performance.now) {
    return performance.now() / 1000;
  }

  return Date.now() / 1000;
}

/**
 * Extract ROS timestamp in seconds.
 *
 * Supported formats:
 * - msg.header.stamp.sec / nanosec
 * - msg.header.stamp.secs / nsecs
 * - msg.stamp.sec / nanosec
 * - msg.stamp.secs / nsecs
 */
export function extractStampSec(message, fallback = getCurrentTimeSec()) {
  const stamp =
    message?.header?.stamp ||
    message?.stamp ||
    message?.header?.time ||
    message?.time;

  if (!stamp) {
    return fallback;
  }

  const sec = toNumber(stamp.sec ?? stamp.secs, null);
  const nsec = toNumber(stamp.nanosec ?? stamp.nsecs, 0);

  if (sec === null || !Number.isFinite(sec)) {
    return fallback;
  }

  return sec + nsec * 1e-9;
}

/**
 * Quaternion to yaw angle.
 *
 * ROS uses quaternion {x, y, z, w}.
 */
export function quaternionToYaw(quaternion = {}) {
  const x = toNumber(quaternion.x, 0);
  const y = toNumber(quaternion.y, 0);
  const z = toNumber(quaternion.z, 0);
  const w = toNumber(quaternion.w, 1);

  const sinyCosp = 2 * (w * z + x * y);
  const cosyCosp = 1 - 2 * (y * y + z * z);

  return normalizeAngleRad(Math.atan2(sinyCosp, cosyCosp));
}

export function poseToXYYaw(poseLike = {}) {
  const pose = poseLike.pose || poseLike;
  const position = pose.position || {};
  const orientation = pose.orientation || {};

  return {
    x: toNumber(position.x, 0),
    y: toNumber(position.y, 0),
    z: toNumber(position.z, 0),
    yaw: quaternionToYaw(orientation),
  };
}

// -----------------------------------------------------------------------------
// Odometry adapter
// -----------------------------------------------------------------------------

/**
 * Normalize nav_msgs/Odometry into a browser telemetry sample.
 */
export function adaptOdometryMessage(message, options = {}) {
  if (!message) {
    return null;
  }

  const pose = message.pose?.pose || message.pose || {};
  const twist = message.twist?.twist || message.twist || {};

  const poseXYYaw = poseToXYYaw(pose);

  const linear = twist.linear || {};
  const angular = twist.angular || {};

  const linearX = toNumber(linear.x, 0);
  const linearY = toNumber(linear.y, 0);
  const angularZ = toNumber(angular.z, 0);

  const speed =
    options.speedMode === "norm"
      ? Math.sqrt(linearX * linearX + linearY * linearY)
      : linearX;

  return {
    sourceType: "nav_msgs/Odometry",
    t: extractStampSec(message),
    x: poseXYYaw.x,
    y: poseXYYaw.y,
    z: poseXYYaw.z,
    yaw: poseXYYaw.yaw,
    speed,
    linearX,
    linearY,
    angularZ,
    raw: options.includeRaw ? message : undefined,
  };
}

// -----------------------------------------------------------------------------
// Pose / Path adapters
// -----------------------------------------------------------------------------

export function adaptPoseStampedMessage(message, options = {}) {
  if (!message) {
    return null;
  }

  const pose = message.pose || message;
  const poseXYYaw = poseToXYYaw(pose);

  return {
    sourceType: "geometry_msgs/PoseStamped",
    t: extractStampSec(message),
    x: poseXYYaw.x,
    y: poseXYYaw.y,
    z: poseXYYaw.z,
    yaw: poseXYYaw.yaw,
    raw: options.includeRaw ? message : undefined,
  };
}

/**
 * Normalize nav_msgs/Path into an array of path points.
 */
export function adaptPathMessage(message, options = {}) {
  if (!message) {
    return [];
  }

  const poses = Array.isArray(message.poses)
    ? message.poses
    : Array.isArray(message.path)
      ? message.path
      : [];

  return poses
    .map((poseStamped, index) => {
      const adapted = adaptPoseStampedMessage(poseStamped, options);

      if (!adapted) {
        return null;
      }

      return {
        ...adapted,
        sourceType: "nav_msgs/Path",
        index,
      };
    })
    .filter(Boolean);
}

/**
 * Accept either nav_msgs/Path or a plain array of {x, y, yaw?}.
 */
export function adaptReferencePath(input, options = {}) {
  if (Array.isArray(input)) {
    return input
      .filter((point) => isFiniteNumber(point?.x) && isFiniteNumber(point?.y))
      .map((point, index) => ({
        index,
        x: toNumber(point.x, 0),
        y: toNumber(point.y, 0),
        z: toNumber(point.z, 0),
        yaw: isFiniteNumber(point.yaw) ? toNumber(point.yaw, 0) : null,
        t: isFiniteNumber(point.t) ? toNumber(point.t, 0) : null,
      }));
  }

  return adaptPathMessage(input, options);
}

// -----------------------------------------------------------------------------
// Command adapters
// -----------------------------------------------------------------------------

/**
 * Normalize geometry_msgs/Twist or TwistStamped.
 */
export function adaptTwistMessage(message, options = {}) {
  if (!message) {
    return null;
  }

  const twist = message.twist || message;

  const linear = twist.linear || {};
  const angular = twist.angular || {};

  const linearX = toNumber(linear.x, 0);
  const linearY = toNumber(linear.y, 0);
  const angularZ = toNumber(angular.z, 0);

  const speed =
    options.speedMode === "norm"
      ? Math.sqrt(linearX * linearX + linearY * linearY)
      : linearX;

  return {
    sourceType: message.twist
      ? "geometry_msgs/TwistStamped"
      : "geometry_msgs/Twist",
    t: extractStampSec(message),
    linearX,
    linearY,
    linearZ: toNumber(linear.z, 0),
    angularX: toNumber(angular.x, 0),
    angularY: toNumber(angular.y, 0),
    angularZ,
    speed,
    steeringProxy: angularZ,
    raw: options.includeRaw ? message : undefined,
  };
}

/**
 * Normalize Ackermann command messages.
 *
 * Supported:
 * - ackermann_msgs/AckermannDrive
 * - ackermann_msgs/AckermannDriveStamped
 */
export function adaptAckermannMessage(message, options = {}) {
  if (!message) {
    return null;
  }

  const drive = message.drive || message;

  return {
    sourceType: message.drive
      ? "ackermann_msgs/AckermannDriveStamped"
      : "ackermann_msgs/AckermannDrive",
    t: extractStampSec(message),
    steering: toNumber(drive.steering_angle, 0),
    steeringAngle: toNumber(drive.steering_angle, 0),
    steeringAngleVelocity: toNumber(drive.steering_angle_velocity, 0),
    speed: toNumber(drive.speed, 0),
    acceleration: toNumber(drive.acceleration, 0),
    jerk: toNumber(drive.jerk, 0),
    raw: options.includeRaw ? message : undefined,
  };
}

/**
 * Normalize QCar 2 style motor command messages.
 *
 * The thesis/repo notes mention:
 * - motor_throttle
 * - steering_angle
 */
export function adaptQCarMotorCommandMessage(message, options = {}) {
  if (!message) {
    return null;
  }

  const speed =
    message.motor_throttle ??
    message.throttle ??
    message.speed ??
    message.velocity ??
    0;

  const steering =
    message.steering_angle ??
    message.steering ??
    message.steer ??
    message.delta ??
    0;

  return {
    sourceType: "qcar2_interfaces/MotorCommands",
    t: extractStampSec(message),
    speed: toNumber(speed, 0),
    steering: toNumber(steering, 0),
    steeringAngle: toNumber(steering, 0),
    raw: options.includeRaw ? message : undefined,
  };
}

/**
 * Generic command adapter.
 *
 * It tries to infer the command format from common fields.
 */
export function adaptCommandMessage(message, options = {}) {
  if (!message) {
    return null;
  }

  if (message.twist || message.linear || message.angular) {
    return adaptTwistMessage(message, options);
  }

  if (
    message.drive ||
    "steering_angle" in message ||
    "steering_angle_velocity" in message
  ) {
    return adaptAckermannMessage(message, options);
  }

  if (
    "motor_throttle" in message ||
    "steering" in message ||
    "steering_angle" in message
  ) {
    return adaptQCarMotorCommandMessage(message, options);
  }

  return {
    sourceType: "unknown_command",
    t: extractStampSec(message),
    speed: toNumber(
      message.speed ?? message.linear_x ?? message.linearX ?? message.data,
      0
    ),
    steering: toNumber(
      message.steering ?? message.steering_angle ?? message.angular_z,
      0
    ),
    angularZ: toNumber(message.angular_z ?? message.angularZ, 0),
    raw: options.includeRaw ? message : undefined,
  };
}

// -----------------------------------------------------------------------------
// Collision adapters
// -----------------------------------------------------------------------------

/**
 * Normalize collision/contact messages.
 *
 * Supported:
 * - std_msgs/Bool: { data: true }
 * - gazebo_msgs/ContactsState: { states: [...] }
 * - custom: { collision: true }, { collided: true }, { count: N }
 */
export function adaptCollisionMessage(message, options = {}) {
  if (!message) {
    return {
      sourceType: "collision",
      t: getCurrentTimeSec(),
      collision: false,
      collisionCount: 0,
    };
  }

  const states = Array.isArray(message.states) ? message.states : null;

  if (states) {
    return {
      sourceType: "gazebo_msgs/ContactsState",
      t: extractStampSec(message),
      collision: states.length > 0,
      collisionCount: states.length,
      raw: options.includeRaw ? message : undefined,
    };
  }

  const collision =
    message.data === true ||
    message.collision === true ||
    message.collided === true ||
    toNumber(message.count, 0) > 0 ||
    toNumber(message.collisionCount, 0) > 0;

  return {
    sourceType: "collision",
    t: extractStampSec(message),
    collision,
    collisionCount: toNumber(
      message.count ?? message.collisionCount ?? (collision ? 1 : 0),
      collision ? 1 : 0
    ),
    raw: options.includeRaw ? message : undefined,
  };
}

// -----------------------------------------------------------------------------
// Combined telemetry sample builder
// -----------------------------------------------------------------------------

/**
 * Build a single telemetry sample from latest odometry, command, and collision.
 */
export function buildTelemetrySample({
  odometry,
  command,
  collision,
  referencePathPoint,
  extra = {},
} = {}) {
  if (!odometry) {
    return null;
  }

  const sample = {
    t: odometry.t ?? getCurrentTimeSec(),

    x: odometry.x,
    y: odometry.y,
    z: odometry.z ?? 0,
    yaw: odometry.yaw ?? 0,

    speed: command?.speed ?? odometry.speed ?? 0,
    linearX: command?.linearX ?? odometry.linearX ?? 0,
    angularZ: command?.angularZ ?? odometry.angularZ ?? 0,

    steering:
      command?.steering ??
      command?.steeringAngle ??
      command?.steeringProxy ??
      command?.angularZ ??
      null,

    collision: collision?.collision === true,
    collisionCount: collision?.collisionCount ?? 0,

    referenceX: referencePathPoint?.x ?? null,
    referenceY: referencePathPoint?.y ?? null,
    referenceYaw: referencePathPoint?.yaw ?? null,

    ...extra,
  };

  return sample;
}

/**
 * Adapter registry for external callers that want a unified API.
 */
export const ROS_MESSAGE_ADAPTERS = {
  odometry: adaptOdometryMessage,
  poseStamped: adaptPoseStampedMessage,
  path: adaptPathMessage,
  referencePath: adaptReferencePath,
  twist: adaptTwistMessage,
  ackermann: adaptAckermannMessage,
  qcarMotorCommand: adaptQCarMotorCommandMessage,
  command: adaptCommandMessage,
  collision: adaptCollisionMessage,
};
