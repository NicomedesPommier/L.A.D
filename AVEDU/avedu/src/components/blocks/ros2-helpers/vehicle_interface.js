// =============================================================================
// vehicle_interface.js
// Generator for the `vehicleInterface` RosFlow node ("Vehicle Interface").
//
// Last stage of the modular driving stack — the only node that talks to the car:
//   /steer_cmd (Float32 rad) + /speed_cmd (Float32 m/s) ─▶ /cmd_vel (Twist)
//   Ackermann (bicycle model): angular.z = v · tan(δ) / L
// Safety lives here, in one place:
//   - any Bool on stop_topics = True  → stop   (Obstacle Detector, pedestrian, e-stop…)
//   - steer or speed command older than `timeout` → stop (a crashed node can't run away)
//
// QCar mode (canvas.connect_to_qcar): ALSO publishes qcar2_interfaces/MotorCommands
// (steering_angle = δ + steer_offset rad, motor_throttle = v m/s) on /qcar2_motor_speed_cmd —
// the topic the physical QCar's hardware node drives its motors from, and the one the
// research page's digital twin mirrors. Same stops and watchdog. steer_offset (live)
// trims THIS car's crooked steering (find it with the Steering Calibration block);
// it's published on /qcar2_steer_offset so the twin subtracts it again.
// =============================================================================

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

export function generateVehicleInterfaceCode(d) {
  if (!d) return "";
  const {
    nodeName    = "vehicle_interface",
    steerTopic  = "/steer_cmd",
    speedTopic  = "/speed_cmd",
    cmdVelTopic = "/cmd_vel",
    stopTopics  = "",
    wheelbase   = 0.26,
    maxAngular  = 2.0,
    timeout     = 0.5,
    rateHz      = 20,
    motorTopic  = "/qcar2_motor_speed_cmd",
    maxSteer    = 0.5,
    steerOffset = 0.0,     // rad — this car's steering trim (Steering Calibration block)
    offsetTopic = "/qcar2_steer_offset",
    canvasId,
  } = d;
  const qcar = Boolean(d?.isQCarMode);
  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const t = (x) => enforceWorkspace(x, ctx);
  const stops = String(stopTopics).split(/[,\s]+/).map((s) => s.trim()).filter(Boolean).map(t);
  const className = pascalCase(nodeName);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Vehicle Interface — ${steerTopic} + ${speedTopic} → ${cmdVelTopic}
# angular.z = v · tan(δ) / L   (L = ${wheelbase} m)
# Stop if any of: ${stops.length ? stops.join(", ") : "(no stop topics)"} is True,
# or a command is older than ${timeout} s.${qcar ? `
# QCar mode: also drives the real car — MotorCommands on ${motorTopic}
#   steering_angle = δ (clamped to ±max_steer) + steer_offset, motor_throttle = v (m/s)
#   steer_offset (live) trims THIS car's steering — find it with the Steering
#   Calibration block. It's published on ${offsetTopic} so the twin subtracts it.` : ""}
# =============================================================================

import math
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
${LIVE_PARAMS_IMPORT_PY}
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32${qcar ? `
from qcar2_interfaces.msg import MotorCommands` : ""}


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('steer_topic',   '${t(steerTopic)}')
        self.declare_parameter('speed_topic',   '${t(speedTopic)}')
        self.declare_parameter('cmd_vel_topic', '${t(cmdVelTopic)}')
        self.declare_parameter('stop_topics',   '${stops.join(",")}')   # comma-separated Bool topics
        self.declare_parameter('wheelbase',     ${pyFloat(wheelbase, 0.26)})   # m
        self.declare_parameter('max_angular',   ${pyFloat(maxAngular, 2.0)})   # rad/s
        self.declare_parameter('timeout',       ${pyFloat(timeout, 0.5)})      # s
        self.declare_parameter('rate_hz',       ${pyFloat(rateHz, 20)})${qcar ? `
        self.declare_parameter('motor_topic',   '${motorTopic}')   # the QCar's motor command topic
        self.declare_parameter('max_steer',     ${pyFloat(maxSteer, 0.5)})      # rad, physical limit ≈ 0.5
        self.declare_parameter('steer_offset',  ${pyFloat(steerOffset, 0.0)})      # rad, added to the car's steering (calibration)
        self.declare_parameter('offset_topic',  '${offsetTopic}')` : ""}

        gp = lambda n: self.get_parameter(n).value
        self._L, self._w_max, self._timeout = float(gp('wheelbase')), float(gp('max_angular')), float(gp('timeout'))
        self._steer = self._speed = None          # (value, monotonic time)
        self._stops = {}

        self.create_subscription(Float32, gp('steer_topic'), lambda m: setattr(self, '_steer', (float(m.data), time.monotonic())), 10)
        self.create_subscription(Float32, gp('speed_topic'), lambda m: setattr(self, '_speed', (float(m.data), time.monotonic())), 10)
        for topic in [s.strip() for s in str(gp('stop_topics')).split(',') if s.strip()]:
            self._stops[topic] = False
            self.create_subscription(Bool, topic, lambda m, t=topic: self._stops.__setitem__(t, bool(m.data)), 10)
        self._pub = self.create_publisher(Twist, gp('cmd_vel_topic'), 10)${qcar ? `
        self._max_steer = abs(float(gp('max_steer')))
        self._steer_offset = float(gp('steer_offset'))
        self._motor_pub = self.create_publisher(MotorCommands, gp('motor_topic'), 10)
        self._offset_pub = self.create_publisher(Float32, gp('offset_topic'), 10)` : ""}
        self.create_timer(1.0 / max(1.0, float(gp('rate_hz'))), self._tick)
        self._why = None

${liveParamsInitPy({
    wheelbase:   ["'_L'",       "lambda v: max(float(v), 1e-3)"],
    max_angular: ["'_w_max'",   "float"],
    timeout:     ["'_timeout'", "float"],
    ...(qcar ? {
      max_steer:    ["'_max_steer'", "lambda v: abs(float(v))"],
      steer_offset: ["'_steer_offset'", "float"],
    } : {}),
  })}

    def _fresh(self, cmd):
        return cmd is not None and time.monotonic() - cmd[1] < self._timeout

    def _tick(self):
        msg = Twist()
        why = None
        if any(self._stops.values()):
            why = 'stop topic: ' + ', '.join(t for t, on in self._stops.items() if on)
        elif not self._fresh(self._speed):
            why = 'no fresh /speed_cmd'
        elif not self._fresh(self._steer):
            why = 'no fresh /steer_cmd'
        v = delta = 0.0
        if why is None:
            v, delta = self._speed[0], self._steer[0]
            msg.linear.x = v
            msg.angular.z = max(-self._w_max, min(self._w_max, v * math.tan(delta) / self._L))${qcar ? `
        self._publish_motor(v, delta)` : ""}
        if why != self._why:
            self._why = why
            if why:
                self.get_logger().warn(f'Holding the car: {why}')
            else:
                self.get_logger().info('Driving')
        self._pub.publish(msg)
${qcar ? `
    def _publish_motor(self, v, delta):
        m = MotorCommands()
        m.motor_names = ['steering_angle', 'motor_throttle']
        # Clamp the intended steering, then trim it for this car's steering offset.
        steer = max(-self._max_steer, min(self._max_steer, float(delta))) + self._steer_offset
        m.values = [steer, float(v)]
        self._motor_pub.publish(m)
        self._offset_pub.publish(Float32(data=float(self._steer_offset)))
` : ""}

def _stop_signal(*_):
    raise KeyboardInterrupt


def main(args=None):
    # No rclpy signal handlers: rclpy's own SIGINT handler shuts ROS down BEFORE
    # the finally block runs, so the stop command below could never be sent — and
    # the car keeps its last command (the QCar's hardware node holds it). Ctrl+C
    # and SIGTERM (launch / docker stop) both raise KeyboardInterrupt instead.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _stop_signal)     # explicit: a background launch may start us with SIGINT ignored
    signal.signal(signal.SIGTERM, _stop_signal)
    node = ${className}()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise   # a real error while driving — show it
        # else: shutdown raced the executor; nothing to report
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)    # a second Ctrl+C mustn't skip the stop
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if rclpy.ok():
            for _ in range(3):           # leave the car stopped (3× in case one is lost)
                node._pub.publish(Twist())${qcar ? `
                node._publish_motor(0.0, 0.0)` : ""}
                time.sleep(0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
