// src/components/bench/rosTelemetrySubscriber.js

/**
 * ROS 2 telemetry subscriber for L.A.D.
 *
 * Uses an existing subscribeTopic() implementation.
 * Does NOT create its own WebSocket or ROSLIB.Ros instance.
 *
 * Responsibilities:
 * - Subscribe to configured ROS 2 topics.
 * - Forward incoming messages to callbacks.
 * - Track received message counts.
 * - Release subscriptions on stop.
 *
 * Message normalization and KPI computation are handled elsewhere.
 */

export const DEFAULT_TELEMETRY_TOPICS = {
  odometry: {
    name: "/odom",
    messageType: "nav_msgs/Odometry",
    throttleRate: 50,
    queueSize: 5,
  },

  path: {
    name: "/planned_path",
    messageType: "nav_msgs/Path",
    throttleRate: 0,
    queueSize: 1,
  },

  command: {
    name: "/cmd_vel",
    messageType: "geometry_msgs/Twist",
    throttleRate: 50,
    queueSize: 5,
  },

  collision: {
    name: "",
    messageType: "std_msgs/Bool",
    throttleRate: 0,
    queueSize: 5,
  },
};

const TELEMETRY_KEYS = [
  "odometry",
  "path",
  "command",
  "collision",
];

function normalizeTopicConfig(defaultConfig, override) {
  if (override === false || override === null) {
    return null;
  }

  if (typeof override === "string") {
    return {
      ...defaultConfig,
      name: override.trim(),
    };
  }

  return {
    ...defaultConfig,
    ...(override || {}),
  };
}

export function createRosTelemetrySubscriber({
  subscribeTopic,
  topics = {},
  callbacks = {},
  resolveTopic = (name) => name,
} = {}) {
  if (typeof subscribeTopic !== "function") {
    throw new Error(
      "rosTelemetrySubscriber requires a subscribeTopic function."
    );
  }

  let running = false;

  const subscriptions = [];

  const statistics = {
    odometry: 0,
    path: 0,
    command: 0,
    collision: 0,
  };

  const lastReceivedAt = {
    odometry: null,
    path: null,
    command: null,
    collision: null,
  };

  const resolvedTopics = {};

  function reportError(error, source) {
    try {
      callbacks.onError?.(error, source);
    } catch (callbackError) {
      console.error(
        "[ROS Telemetry] Error callback failed:",
        callbackError
      );
    }
  }

  function getStatus() {
    return {
      running,

      subscriptionCount: subscriptions.length,

      topics: { ...resolvedTopics },

      messageCount: { ...statistics },

      lastReceivedAt: { ...lastReceivedAt },
    };
  }

  function notifyStatus() {
    try {
      callbacks.onStatusChange?.(getStatus());
    } catch (error) {
      reportError(error, "status");
    }
  }

  function forwardMessage(key, message) {
    if (!running) {
      return;
    }

    statistics[key] += 1;

    // Wall-clock reception time is for diagnostics only.
    // ROS message timestamps remain the source of trial timing.
    lastReceivedAt[key] = Date.now();

    const callbackNames = {
      odometry: "onOdometry",
      path: "onPath",
      command: "onCommand",
      collision: "onCollision",
    };

    try {
      const callbackName = callbackNames[key];

      callbacks[callbackName]?.(message);

      callbacks.onMessage?.({
        source: key,
        message,
        receivedAt: lastReceivedAt[key],
      });
    } catch (error) {
      reportError(error, key);
    }
  }

  function subscribe(key) {
    const defaultConfig = DEFAULT_TELEMETRY_TOPICS[key];

    const config = normalizeTopicConfig(
      defaultConfig,
      topics[key]
    );

    if (!config || config.enabled === false || !config.name) {
      return;
    }

    const topicName = resolveTopic(config.name);

    if (!topicName) {
      return;
    }

    resolvedTopics[key] = topicName;

    const unsubscribe = subscribeTopic(
      topicName,
      config.messageType,
      (message) => forwardMessage(key, message),
      {
        throttle_rate: config.throttleRate,
        queue_size: config.queueSize,
      }
    );

    subscriptions.push({
      key,
      topicName,
      unsubscribe,
    });
  }

  function start() {
    if (running) {
      return getStatus();
    }

    running = true;

    try {
      TELEMETRY_KEYS.forEach(subscribe);
    } catch (error) {
      stop();

      reportError(error, "subscription");

      throw error;
    }

    notifyStatus();

    return getStatus();
  }

  function stop() {
    running = false;

    while (subscriptions.length > 0) {
      const subscription = subscriptions.pop();

      try {
        if (typeof subscription.unsubscribe === "function") {
          subscription.unsubscribe();
        }
      } catch (error) {
        reportError(error, subscription.key);
      }
    }

    notifyStatus();

    return getStatus();
  }

  return {
    start,
    stop,
    getStatus,
  };
}
