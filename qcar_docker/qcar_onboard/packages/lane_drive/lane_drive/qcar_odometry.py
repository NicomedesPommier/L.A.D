#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# QCar Odometry — where the car thinks it is, from its own sensors
#   in : /qcar2_joint (encoder) · /qcar2_imu (gyro) · /qcar2_motor_speed_cmd (yaw_source = command)
#   out: /odom_raw (nav_msgs/Odometry, frame map) · reset with /initialpose
#   v = encoder_sign · counts/s · cps_to_mps ;  ω = gyro_z − gyro_bias  (or v·tan δ / L)
# Dead reckoning drifts: compare it with the sim car in the simulator's Odometry widget.
# =============================================================================

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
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


class QcarOdometry(Node):
    def __init__(self):
        super().__init__('qcar_odometry')

        self.declare_parameter('joint_topic',       '/qcar2_joint')
        self.declare_parameter('imu_topic',         '/qcar2_imu')
        self.declare_parameter('cmd_topic',         '/qcar2_motor_speed_cmd')
        self.declare_parameter('odom_topic',        '/odom_raw')
        self.declare_parameter('initialpose_topic', '/initialpose')
        self.declare_parameter('frame_id',          'map')
        self.declare_parameter('yaw_source',        'gyro')         # gyro | command
        self.declare_parameter('gyro_bias',         0.011)       # rad/s, subtracted from gyro z
        self.declare_parameter('bias_calib_s',      2.0)         # s at rest averaging the gyro → gyro_bias (0 = off)
        self.declare_parameter('calibrate',         False)       # set true → measure the gyro bias again (car still)
        self.declare_parameter('cps_to_mps',        0.000006865916377)  # encoder counts/s → m/s
        self.declare_parameter('encoder_sign',      1.0)        # -1.0 if forward reads negative
        self.declare_parameter('speed_scale',       1.233)        # real distance ÷ odometry distance
        self.declare_parameter('wheelbase',         0.26)       # m (yaw_source = command)
        self.declare_parameter('init_x',            -1.397)      # m, map frame
        self.declare_parameter('init_y',            -2.135)
        self.declare_parameter('init_yaw',          -0.733)     # rad
        self.declare_parameter('reset',             False)       # set true → back to init_x/y/yaw
        self.declare_parameter('rate_hz',           50.0)
        self.declare_parameter('sensor_timeout',    0.3)         # s without encoder data → v = 0

        gp = lambda n: self.get_parameter(n).value
        self._yaw_source, self._bias = str(gp('yaw_source')), float(gp('gyro_bias'))
        self._k, self._sign, self._L = float(gp('cps_to_mps')), float(gp('encoder_sign')), float(gp('wheelbase'))
        self._scale = float(gp('speed_scale'))
        self._init = [float(gp('init_x')), float(gp('init_y')), float(gp('init_yaw'))]
        self._timeout, self._frame = float(gp('sensor_timeout')), str(gp('frame_id'))

        self._v = 0.0              # latest wheel speed (m/s)
        self._v_t = None           # when it arrived (monotonic s)
        self._gyro_sum, self._gyro_n, self._gyro_t = 0.0, 0, None
        self._gyro_w = 0.0         # last averaged gyro z — held on ticks with no new sample
        self._cmd_curv = 0.0       # commanded path curvature tan(δ)/L (yaw_source = command)
        self._distance = 0.0
        self._reset_pose()
        self._last = time.monotonic()
        self._calib = None         # {'until', 'sum', 'n'} while measuring the gyro bias
        self._start_calibration(float(gp('bias_calib_s')))

        self.create_subscription(JointState, gp('joint_topic'), self._joint_cb, 10)
        self.create_subscription(Imu, gp('imu_topic'), self._imu_cb, 50)
        self.create_subscription(MotorCommands, gp('cmd_topic'), self._cmd_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, gp('initialpose_topic'), self._initialpose_cb, 10)
        self._pub = self.create_publisher(Odometry, gp('odom_topic'), 10)
        self.create_timer(1.0 / max(1.0, float(gp('rate_hz'))), self._tick)

        # Live tuning: `ros2 param set` / the Params widget update these in place.
        self.add_on_set_parameters_callback(live_params(self, {
            'yaw_source': ('_yaw_source', live_choice('gyro', 'command')),
            'gyro_bias': ('_bias', float),
            'cps_to_mps': ('_k', float),
            'encoder_sign': ('_sign', float),
            'speed_scale': ('_scale', float),
            'wheelbase': ('_L', lambda v: max(float(v), 1e-3)),
            'init_x': (lambda v: self._init.__setitem__(0, float(v)), float),
            'init_y': (lambda v: self._init.__setitem__(1, float(v)), float),
            'init_yaw': (lambda v: self._init.__setitem__(2, float(v)), float),
            'reset': (lambda v: self._reset_pose() if v else None, bool),
            'calibrate': (lambda v: self._start_calibration(self.get_parameter('bias_calib_s').value or 2.0) if v else None, bool),
        }))
        self.get_logger().info(f'QCar Odometry from ({self._x:.2f}, {self._y:.2f}, {self._yaw:.2f} rad), '
                               f'yaw from {self._yaw_source} → {gp("odom_topic")}')

    # ── inputs ────────────────────────────────────────────────────────────────
    def _joint_cb(self, msg):
        if msg.velocity:
            self._v = self._sign * self._scale * float(msg.velocity[0]) * self._k
            self._v_t = time.monotonic()

    def _imu_cb(self, msg):
        # Average every gyro sample between two ticks (the car's IMU runs at ~1 kHz).
        self._gyro_sum += float(msg.angular_velocity.z)
        self._gyro_n += 1
        self._gyro_t = time.monotonic()

    def _cmd_cb(self, msg):
        cmd = dict(zip(msg.motor_names, msg.values))
        self._cmd_curv = math.tan(float(cmd.get('steering_angle', 0.0))) / self._L

    def _initialpose_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self._set_pose(p.x, p.y, 2.0 * math.atan2(q.z, q.w))
        self.get_logger().info(f'Estimate reset to ({self._x:.2f}, {self._y:.2f}, {self._yaw:.2f} rad)')

    def _reset_pose(self):
        self._set_pose(*self._init)

    def _set_pose(self, x, y, yaw):
        self._x, self._y, self._yaw = float(x), float(y), math.atan2(math.sin(yaw), math.cos(yaw))
        self._distance = 0.0

    # A gyro reads a small non-zero rate even when the car is still, and it
    # changes from car to car and as the IMU warms up (0.008 rad/s measured on
    # LAD's QCar vs Quanser's 0.011). Averaging it at rest removes most heading drift.
    def _start_calibration(self, secs):
        if secs and float(secs) > 0:
            # The window opens at the first gyro sample, not now: DDS discovery
            # can take longer than the window itself.
            self._calib = {'secs': float(secs), 'until': None, 'sum': 0.0, 'n': 0}
            self.get_logger().info(f'Measuring the gyro bias for {float(secs):.1f} s — keep the car still')

    def _calibrate_step(self, now, v, raw_sum, raw_n):
        """Average every raw gyro sample while the car is still. True while calibrating (pose held)."""
        c = self._calib
        if abs(v) > 1e-3:
            self._calib = None
            self.get_logger().warning(f'Car moved during gyro calibration; keeping gyro_bias = {self._bias:.4f}')
            return False
        if c['until'] is None:
            c['until'] = now + c['secs']
        c['sum'] += raw_sum
        c['n'] += raw_n
        if now < c['until'] or c['n'] < 20:
            return True
        self._calib = None
        self._bias = c['sum'] / c['n']
        self.get_logger().info(f'Gyro bias measured: {self._bias:+.4f} rad/s ({c["n"]} samples)')
        return False

    # ── integration ───────────────────────────────────────────────────────────
    def _tick(self):
        now = time.monotonic()
        dt, self._last = now - self._last, now
        if dt <= 0.0 or dt > 0.5:          # first tick or a stall: don't integrate a jump
            return
        fresh = lambda t: t is not None and now - t < self._timeout
        v = self._v if fresh(self._v_t) else 0.0
        raw_sum, raw_n = self._gyro_sum, self._gyro_n
        if raw_n:                           # average the samples since the last tick …
            self._gyro_w = raw_sum / raw_n
            self._gyro_sum, self._gyro_n = 0.0, 0
        if self._calib and fresh(self._gyro_t) and self._calibrate_step(now, v, raw_sum, raw_n):
            return
        if self._yaw_source == 'gyro' and fresh(self._gyro_t):
            w = self._gyro_w - self._bias   # … or hold the last one (IMU slower than rate_hz)
        else:
            w = v * self._cmd_curv

        mid = self._yaw + 0.5 * w * dt     # midpoint heading over the step
        self._x += v * math.cos(mid) * dt
        self._y += v * math.sin(mid) * dt
        self._yaw = math.atan2(math.sin(self._yaw + w * dt), math.cos(self._yaw + w * dt))
        self._distance += abs(v) * dt

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x, msg.pose.pose.position.y = self._x, self._y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(self._yaw / 2), math.cos(self._yaw / 2)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = v, w
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = QcarOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C or SIGTERM
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
