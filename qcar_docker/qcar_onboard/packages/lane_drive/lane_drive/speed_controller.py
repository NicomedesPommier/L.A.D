#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Speed Controller — /speed_ref + /odom_est → /speed_cmd (m/s)
# algorithm (live): pid   ·   options: open_loop | pid
# =============================================================================

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32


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


class SpeedController(Node):
    def __init__(self):
        super().__init__('speed_controller')

        self.declare_parameter('algorithm',  'pid')
        self.declare_parameter('ref_topic',  '/speed_ref')
        self.declare_parameter('odom_topic', '/odom_est')
        self.declare_parameter('cmd_topic',  '/speed_cmd')
        self.declare_parameter('kp',         0.4)
        self.declare_parameter('ki',         0.3)
        self.declare_parameter('kd',         0.0)
        self.declare_parameter('v_min',      0.0)       # m/s
        self.declare_parameter('v_max',      0.5)       # m/s
        self.declare_parameter('max_accel',  0.8)   # m/s² (0 = no limit)
        self.declare_parameter('max_decel',  1.5)   # m/s² (0 = no limit)
        self.declare_parameter('rate_hz',    20.0)
        self.declare_parameter('cap_at_ref', True)   # governor
        self.declare_parameter('allow_reverse', True)

        gp = lambda n: self.get_parameter(n).value
        self._algo = str(gp('algorithm'))
        self._kp, self._ki, self._kd = float(gp('kp')), float(gp('ki')), float(gp('kd'))
        self._v_min, self._v_max = float(gp('v_min')), float(gp('v_max'))
        self._acc, self._dec = float(gp('max_accel')), float(gp('max_decel'))
        self._cap = bool(gp('cap_at_ref'))
        self._reverse = bool(gp('allow_reverse'))

        self._ref, self._v = 0.0, 0.0
        self._last_pose = None
        self._ei, self._e_prev, self._cmd = 0.0, None, 0.0
        self._clipped = False            # last output was slew/limit-clipped → freeze ∫e
        self._last_ref = None
        self._t_prev = time.monotonic()
        self.create_subscription(Float32, gp('ref_topic'), lambda m: setattr(self, '_ref', float(m.data)), 10)
        self.create_subscription(Odometry, gp('odom_topic'), self._odom_cb, 10)
        self._pub = self.create_publisher(Float32, gp('cmd_topic'), 10)
        self.create_timer(1.0 / max(1.0, float(gp('rate_hz'))), self._tick)

        # Live tuning: `ros2 param set` / the Params widget update these in place.
        self.add_on_set_parameters_callback(live_params(self, {
            'algorithm': (lambda v: self._switch(v), live_choice('open_loop', 'pid')),
            'kp': ('_kp', float),
            'ki': ('_ki', float),
            'kd': ('_kd', float),
            'v_min': ('_v_min', float),
            'v_max': ('_v_max', float),
            'max_accel': ('_acc', float),
            'max_decel': ('_dec', float),
            'cap_at_ref': ('_cap', bool),
            'allow_reverse': ('_reverse', bool),
        }))
        self.get_logger().info(f'Speed control: {self._algo}')

    def _switch(self, algo):
        self._algo = algo
        self._ei, self._e_prev = 0.0, None
        self.get_logger().info(f'Speed algorithm → {algo}')

    def _odom_cb(self, msg):
        # The browser sim publishes /odom with zero twist → speed from pose differences.
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        now = time.monotonic()
        if self._last_pose is not None:
            x0, y0, t0 = self._last_pose
            dt = now - t0
            if dt > 1e-3:
                v = ((p.x - x0) * math.cos(yaw) + (p.y - y0) * math.sin(yaw)) / dt
                self._v = 0.7 * self._v + 0.3 * v
        self._last_pose = (p.x, p.y, now)

    def open_loop(self, ref, dt):
        return ref

    def pid(self, ref, dt):
        if self._last_ref is not None and ref * self._last_ref < 0:
            self._ei, self._e_prev = 0.0, None        # direction flipped: start fresh
        self._last_ref = ref
        e = ref - self._v
        if abs(ref) <= 1e-3 and abs(self._v) < 0.02:
            self._ei = 0.0                       # parked: don't wind up
        if not self._clipped:
            self._ei = max(-1.0, min(1.0, self._ei + e * dt))
        de = 0.0 if self._e_prev is None else (e - self._e_prev) / dt
        self._e_prev = e
        return ref + self._kp * e + self._ki * self._ei + self._kd * de

    def _tick(self):
        now = time.monotonic()
        dt = max(1e-3, now - self._t_prev)
        self._t_prev = now
        raw = getattr(self, self._algo)(self._ref, dt)
        lo = -self._v_max if self._reverse else self._v_min
        target = max(lo, min(self._v_max, raw))
        # The command never points the OTHER way from the reference (a PID
        # braking from forward motion must not command reverse), and a zero
        # reference means stop. Governor: never beyond the reference either.
        if self._ref > 0:
            target = max(0.0, target)
            if self._cap:
                target = min(target, self._ref)
        elif self._ref < 0:
            target = min(0.0, target)
            if self._cap:
                target = max(target, self._ref)
        else:
            target = 0.0
        # Slew limit — what a real drivetrain can do.
        if self._acc > 0 and target > self._cmd:
            target = min(target, self._cmd + self._acc * dt)
        if self._dec > 0 and target < self._cmd:
            target = max(target, self._cmd - self._dec * dt)
        self._clipped = abs(target - raw) > 1e-6
        self._cmd = target
        self._pub.publish(Float32(data=float(target)))


def main(args=None):
    rclpy.init(args=args)
    node = SpeedController()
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
