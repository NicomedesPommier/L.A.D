// src/hooks/useSharedRosSubscription.js

// Reuses the nearest RosBridgeProvider.
// Safe in routes without that provider.

import { useCallback, useContext } from "react";
import ROSLIB from "roslib";
import { RosBridgeContext } from "./useRosBridge";

export function useSharedRosSubscription() {
  const bridge = useContext(RosBridgeContext);

  const ros = bridge?.ros;
  const connected = Boolean(bridge?.connected);

  const subscribeTopic = useCallback(
    (name, messageType, callback, options = {}) => {
      const connection = ros?.current;

      if (!connected || !connection) {
        return () => {};
      }

      const topic = new ROSLIB.Topic({
        ros: connection,
        name,
        messageType,
        throttle_rate: options.throttle_rate ?? 50,
        queue_size: options.queue_size ?? 1,
      });

      topic.subscribe(callback);

      return () => {
        try {
          topic.unsubscribe(callback);
        } catch (error) {
          console.warn(
            `[ROS Telemetry] unsubscribe failed for ${name}:`,
            error
          );
        }
      };
    },
    [ros, connected]
  );

  return {
    connected,
    error: bridge?.error ?? null,
    hasProvider: Boolean(bridge),
    subscribeTopic,
  };
}
