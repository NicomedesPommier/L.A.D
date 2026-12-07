#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Vehicle Interface — /steer_cmd + /speed_cmd → /cmd_vel
# angular.z = v · tan(δ) / L   (L = 0.26 m)
# Stop if any of: /obstacle/detected, /lane_localizer/lost is True,
# or a command is older than 0.5 s.
# QCar mode: also drives the real car — MotorCommands on /qcar2_motor_speed_cmd
#   steering_angle = δ (clamped to ±max_steer) + steer_offset, motor_throttle = v (m/s)
#   steer_offset (live) trims THIS car's steering — find it with the Steering
#   Calibration block. It's published on /qcar2_steer_offset so the twin subtracts it.
# =============================================================================

import math
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32
from qcar2_interfaces.msg import MotorCommands


def live_choice(*options):
    """Converter for string parameters that only accept a fixed set of values."""
    def conv(v):
        if str(v) not in options:
            raise ValueError(f"must be one of {', '.join(options)}")
        return str(v)
    return conv


def live_params(node, bindings):
    """Make `ros2 param set` (and the Params widget) retune a running node.

    bindings: {param_name: (target, converter)} — the new value goes through
    converter and is then written to the node attribute named by target (or
    passed to target when it is a callable). Unlisted parameters are only read
    at startup, so changing them is refused with a reason instead of silently
    having no effect.
    """
    def on_set(params):
        staged = []
        for p in params:
            if p.name in bindings:
                target, conv = bindings[p.name]
                try:
                    staged.append((p.name, target, conv(p.value)))
                except (TypeError, ValueError) as e:
                    return SetParametersResult(successful=False, reason=f'{p.name}: {e}')
            elif p.name != 'use_sim_time' and not p.name.startswith('qos_overrides.'):
                return SetParametersResult(
                    successful=False,
                    reason=f"'{p.name}' is only read at startup - restart the node to apply it")
        for name, target, value in staged:
            if callable(target):
                target(value)
            else:
                setattr(node, target, value)
            node.get_logger().info(f'[live param] {name} = {value}')
        return SetParametersResult(successful=True)
    return on_set


class VehicleInterface(Node):
    def __init__(self):
        super().__init__('vehicle_interface')

        self.declare_parameter('steer_topic',   '/steer_cmd')
        self.declare_parameter('speed_topic',   '/speed_cmd')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('stop_topics',   '/obstacle/detected,/lane_localizer/lost')   # comma-separated Bool topics
        self.declare_parameter('wheelbase',     0.26)   # m
        self.declare_parameter('max_angular',   2.0)   # rad/s
        self.declare_parameter('timeout',       0.5)      # s
        self.declare_parameter('rate_hz',       20.0)
        self.declare_parameter('motor_topic',   '/qcar2_motor_speed_cmd')   # the QCar's motor command topic
        self.declare_parameter('max_steer',     0.5)      # rad, physical limit ≈ 0.5
        self.declare_parameter('steer_offset',  -0.115)      # rad, added to the car's steering (calibration)
        self.declare_parameter('offset_topic',  '/qcar2_steer_offset')

        gp = lambda n: self.get_parameter(n).value
        self._L, self._w_max, self._timeout = float(gp('wheelbase')), float(gp('max_angular')), float(gp('timeout'))
        self._steer = self._speed = None          # (value, monotonic time)
        self._stops = {}

        self.create_subscription(Float32, gp('steer_topic'), lambda m: setattr(self, '_steer', (float(m.data), time.monotonic())), 10)
        self.create_subscription(Float32, gp('speed_topic'), lambda m: setattr(self, '_speed', (float(m.data), time.monotonic())), 10)
        for topic in [s.strip() for s in str(gp('stop_topics')).split(',') if s.strip()]:
            self._stops[topic] = False
            self.create_subscription(Bool, topic, lambda m, t=topic: self._stops.__setitem__(t, bool(m.data)), 10)
        self._pub = self.create_publisher(Twist, gp('cmd_vel_topic'), 10)
        self._max_steer = abs(float(gp('max_steer')))
        self._steer_offset = float(gp('steer_offset'))
        self._motor_pub = self.create_publisher(MotorCommands, gp('motor_topic'), 10)
        self._offset_pub = self.create_publisher(Float32, gp('offset_topic'), 10)
        self.create_timer(1.0 / max(1.0, float(gp('rate_hz'))), self._tick)
        self._why = None

        # Live tuning: `ros2 param set` / the Params widget update these in place.
        self.add_on_set_parameters_callback(live_params(self, {
            'wheelbase': ('_L', lambda v: max(float(v), 1e-3)),
            'max_angular': ('_w_max', float),
            'timeout': ('_timeout', float),
            'max_steer': ('_max_steer', lambda v: abs(float(v))),
            'steer_offset': ('_steer_offset', float),
        }))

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
            msg.angular.z = max(-self._w_max, min(self._w_max, v * math.tan(delta) / self._L))
        self._publish_motor(v, delta)
        if why != self._why:
            self._why = why
            if why:
                self.get_logger().warn(f'Holding the car: {why}')
            else:
                self.get_logger().info('Driving')
        self._pub.publish(msg)

    def _publish_motor(self, v, delta):
        m = MotorCommands()
        m.motor_names = ['steering_angle', 'motor_throttle']
        # Clamp the intended steering, then trim it for this car's steering offset.
        steer = max(-self._max_steer, min(self._max_steer, float(delta))) + self._steer_offset
        m.values = [steer, float(v)]
        self._motor_pub.publish(m)
        self._offset_pub.publish(Float32(data=float(self._steer_offset)))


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
    node = VehicleInterface()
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
                node._pub.publish(Twist())
                node._publish_motor(0.0, 0.0)
                time.sleep(0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
