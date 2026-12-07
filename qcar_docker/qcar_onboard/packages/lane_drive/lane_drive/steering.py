#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Steering Controller — /tracking → /steer_cmd (steering angle, rad)
# algorithm (live): pure_pursuit   ·   options: pure_pursuit | stanley | pid_cte
# =============================================================================

import json
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Float32, String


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


class SteeringController(Node):
    def __init__(self):
        super().__init__('steering_controller')

        self.declare_parameter('algorithm',      'pure_pursuit')
        self.declare_parameter('tracking_topic', '/tracking')
        self.declare_parameter('steer_topic',    '/steer_cmd')
        self.declare_parameter('wheelbase',      0.26)    # m
        self.declare_parameter('max_steer',      0.5)      # rad
        # stanley
        self.declare_parameter('stanley_k',      1.5)
        self.declare_parameter('stanley_soft',   0.3)   # m/s, avoids ÷0 at low speed
        # pid_cte
        self.declare_parameter('kp',             2.0)
        self.declare_parameter('ki',             0.0)
        self.declare_parameter('kd',             0.3)
        self.declare_parameter('heading_gain',   1.0)
        self.declare_parameter('feedforward',    True)       # add atan(L·κ)

        gp = lambda n: self.get_parameter(n).value
        self._algo = str(gp('algorithm'))
        self._L, self._max = float(gp('wheelbase')), abs(float(gp('max_steer')))
        self._k, self._soft = float(gp('stanley_k')), float(gp('stanley_soft'))
        self._kp, self._ki, self._kd = float(gp('kp')), float(gp('ki')), float(gp('kd'))
        self._kh, self._ff = float(gp('heading_gain')), bool(gp('feedforward'))

        self._pub = self.create_publisher(Float32, gp('steer_topic'), 10)
        self.create_subscription(String, gp('tracking_topic'), self._tracking_cb, 10)
        self._ei, self._e_prev, self._t_prev = 0.0, None, None

        # Live tuning: `ros2 param set` / the Params widget update these in place.
        self.add_on_set_parameters_callback(live_params(self, {
            'algorithm': (lambda v: self._switch(v), live_choice('pure_pursuit', 'stanley', 'pid_cte')),
            'wheelbase': ('_L', float),
            'max_steer': ('_max', lambda v: abs(float(v))),
            'stanley_k': ('_k', float),
            'stanley_soft': ('_soft', float),
            'kp': ('_kp', float),
            'ki': ('_ki', float),
            'kd': ('_kd', float),
            'heading_gain': ('_kh', float),
            'feedforward': ('_ff', bool),
        }))
        self.get_logger().info(f'Steering: {self._algo}')

    def _switch(self, algo):
        self._algo = algo
        self._ei, self._e_prev = 0.0, None     # fresh integrator for the new law
        self.get_logger().info(f'Steering algorithm → {algo}')

    # ── steering laws ─────────────────────────────────────────────────────────
    def pure_pursuit(self, tr):
        la = tr['lookahead']
        alpha = math.atan2(la['y_car'], la['x_car'])
        return math.atan2(2.0 * self._L * math.sin(alpha), max(la['distance'], 1e-3))

    def stanley(self, tr):
        return tr['heading_error'] - math.atan2(self._k * tr['cte_front'], self._soft + abs(tr['v']))

    def pid_cte(self, tr):
        now = time.monotonic()
        e = tr['cte']
        dt = 0.05 if self._t_prev is None else max(1e-3, now - self._t_prev)
        self._ei = max(-1.0, min(1.0, self._ei + e * dt))
        de = 0.0 if self._e_prev is None else (e - self._e_prev) / dt
        self._e_prev, self._t_prev = e, now
        ff = math.atan(self._L * tr['curvature']) if self._ff else 0.0
        return ff + self._kh * tr['heading_error'] - (self._kp * e + self._ki * self._ei + self._kd * de)

    def _tracking_cb(self, msg):
        try:
            tr = json.loads(msg.data)
        except ValueError:
            return
        delta = 0.0 if tr.get('goal_reached') else getattr(self, self._algo)(tr)
        if tr.get('direction', 1) < 0:
            delta = -delta
        delta = max(-self._max, min(self._max, delta))
        self._pub.publish(Float32(data=float(delta)))


def main(args=None):
    rclpy.init(args=args)
    node = SteeringController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C or SIGTERM (launch / docker stop)
        pass
    except Exception:
        if rclpy.ok():
            raise   # a real error while driving — show it
        # else: SIGTERM raced the executor during shutdown; nothing to report
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
