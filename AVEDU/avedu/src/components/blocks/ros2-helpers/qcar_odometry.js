// =============================================================================
// qcar_odometry.js
// Generator for the `qcarOdometry` RosFlow node ("QCar Odometry").
//
// Dead reckoning from the QCar 2's own sensors — the same node in the
// simulator and on the physical car:
//   /qcar2_joint (JointState, velocity[0] = motor encoder counts/s) ─┐
//   /qcar2_imu   (Imu, angular_velocity.z = yaw rate)  ──────────────┼─▶ /odom_est (nav_msgs/Odometry, map frame)
//   /initialpose (PoseWithCovarianceStamped) ─ reset the estimate ───┘
//
//   v = encoder_sign · speed_scale · counts/s · cps_to_mps   (Quanser's conversion, ekf_fusor.py)
//   ω = gyro_z − gyro_bias  (yaw_source = gyro)  or  v · tan(δ_cmd) / L  (= command)
//   gyro_bias measured at startup: the gyro averaged for bias_calib_s with the car still
//   x, y, yaw integrated at rate_hz from init_x / init_y / init_yaw (map frame)
//
// It publishes /odom_est, never /odom: the simulator's "Stack follows" switch
// decides whether /odom (what the stack reads) is the sim car or this estimate,
// and draws both so the drift between them is visible.
// In the simulator, the sim car publishes the same raw sensors with adjustable
// errors (bias, noise, scale), so drift can be studied before using the car.
// =============================================================================

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";
import { SDCS_SPAWN } from "../../../config/sdcsMat";

export const ODOM_YAW_SOURCES = ["gyro", "command"];

// counts/s → m/s for the QCar 2 motor encoder (Quanser's pal/products/qcar_config.py and
// qcar2_nodes/scripts/ekf_fusor.py): 720 CPR × 4 (quadrature), gears 13·19 / 70·37,
// wheel Ø 0.066 m. Quanser's ROS hardware node uses 70·30 for its own speed
// controller (23 % apart), so at a 0.2 m/s command LAD's QCar measures ~0.175 m/s
// with the wheels off the ground. speed_scale corrects it from a measured drive:
// real distance ÷ odometry distance.
export const QCAR2_CPS_TO_MPS = (1 / (720 * 4)) * ((13 * 19) / (70 * 37)) * 2 * Math.PI * (0.066 / 2);

export function generateQCarOdometryCode(d) {
  if (!d) return "";
  const {
    nodeName         = "qcar_odometry",
    jointTopic       = "/qcar2_joint",
    imuTopic         = "/qcar2_imu",
    odomTopic        = "/odom_est",
    initialPoseTopic = "/initialpose",
    yawSource        = "gyro",
    gyroBias         = 0.011,      // fallback; measured at startup (bias_calib_s)
    biasCalibS       = 2.0,
    cpsToMps         = QCAR2_CPS_TO_MPS,
    encoderSign      = 1.0,
    speedScale       = 1.0,
    wheelbase        = 0.26,
    initX            = SDCS_SPAWN.x,      // SDCS cityscape spawn (config/sdcsMat.js)
    initY            = SDCS_SPAWN.y,
    initYaw          = SDCS_SPAWN.yaw,
    rateHz           = 50,
    canvasId,
  } = d;
  const qcar = Boolean(d?.isQCarMode);
  const ctx = { canvasId, isQCarMode: qcar };
  const t = (x) => enforceWorkspace(x, ctx);
  const ys = ODOM_YAW_SOURCES.includes(yawSource) ? yawSource : "gyro";
  // The steering command: MotorCommands on the car, /cmd_vel in the simulator.
  const cmdTopic = qcar ? "/qcar2_motor_speed_cmd" : t("/cmd_vel");
  const className = pascalCase(nodeName);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# QCar Odometry — where the car thinks it is, from its own sensors
#   in : ${t(jointTopic)} (encoder) · ${t(imuTopic)} (gyro) · ${cmdTopic} (yaw_source = command)
#   out: ${t(odomTopic)} (nav_msgs/Odometry, frame map) · reset with ${t(initialPoseTopic)}
#   v = encoder_sign · counts/s · cps_to_mps ;  ω = gyro_z − gyro_bias  (or v·tan δ / L)
# Dead reckoning drifts: compare it with the sim car in the simulator's Odometry widget.
# =============================================================================

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
${LIVE_PARAMS_IMPORT_PY}
from geometry_msgs.msg import PoseWithCovarianceStamped${qcar ? "" : ", Twist"}
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState${qcar ? `
from qcar2_interfaces.msg import MotorCommands` : ""}


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('joint_topic',       '${t(jointTopic)}')
        self.declare_parameter('imu_topic',         '${t(imuTopic)}')
        self.declare_parameter('cmd_topic',         '${cmdTopic}')
        self.declare_parameter('odom_topic',        '${t(odomTopic)}')
        self.declare_parameter('initialpose_topic', '${t(initialPoseTopic)}')
        self.declare_parameter('frame_id',          'map')
        self.declare_parameter('yaw_source',        '${ys}')         # gyro | command
        self.declare_parameter('gyro_bias',         ${pyFloat(gyroBias, 0.011)})       # rad/s, subtracted from gyro z
        self.declare_parameter('bias_calib_s',      ${pyFloat(biasCalibS, 2.0)})         # s at rest averaging the gyro → gyro_bias (0 = off)
        self.declare_parameter('calibrate',         False)       # set true → measure the gyro bias again (car still)
        self.declare_parameter('cps_to_mps',        ${Number(cpsToMps).toPrecision(10)})  # encoder counts/s → m/s
        self.declare_parameter('encoder_sign',      ${pyFloat(encoderSign, 1.0)})        # -1.0 if forward reads negative
        self.declare_parameter('speed_scale',       ${pyFloat(speedScale, 1.0)})        # real distance ÷ odometry distance
        self.declare_parameter('wheelbase',         ${pyFloat(wheelbase, 0.26)})       # m (yaw_source = command)
        self.declare_parameter('init_x',            ${pyFloat(initX, SDCS_SPAWN.x)})      # m, map frame
        self.declare_parameter('init_y',            ${pyFloat(initY, SDCS_SPAWN.y)})
        self.declare_parameter('init_yaw',          ${pyFloat(initYaw, SDCS_SPAWN.yaw)})     # rad
        self.declare_parameter('reset',             False)       # set true → back to init_x/y/yaw
        self.declare_parameter('rate_hz',           ${pyFloat(rateHz, 50)})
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
        self.create_subscription(${qcar ? "MotorCommands" : "Twist"}, gp('cmd_topic'), self._cmd_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, gp('initialpose_topic'), self._initialpose_cb, 10)
        self._pub = self.create_publisher(Odometry, gp('odom_topic'), 10)
        self.create_timer(1.0 / max(1.0, float(gp('rate_hz'))), self._tick)

${liveParamsInitPy({
    yaw_source:   ["'_yaw_source'", `live_choice(${ODOM_YAW_SOURCES.map((s) => `'${s}'`).join(", ")})`],
    gyro_bias:    ["'_bias'", "float"],
    cps_to_mps:   ["'_k'", "float"],
    encoder_sign: ["'_sign'", "float"],
    speed_scale:  ["'_scale'", "float"],
    wheelbase:    ["'_L'", "lambda v: max(float(v), 1e-3)"],
    init_x:       ["lambda v: self._init.__setitem__(0, float(v))", "float"],
    init_y:       ["lambda v: self._init.__setitem__(1, float(v))", "float"],
    init_yaw:     ["lambda v: self._init.__setitem__(2, float(v))", "float"],
    reset:        ["lambda v: self._reset_pose() if v else None", "bool"],
    calibrate:    ["lambda v: self._start_calibration(self.get_parameter('bias_calib_s').value or 2.0) if v else None", "bool"],
  })}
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

    def _cmd_cb(self, msg):${qcar ? `
        cmd = dict(zip(msg.motor_names, msg.values))
        self._cmd_curv = math.tan(float(cmd.get('steering_angle', 0.0))) / self._L` : `
        # /cmd_vel carries a yaw rate; the curvature it asks for is ω / v.
        v = float(msg.linear.x)
        self._cmd_curv = float(msg.angular.z) / v if abs(v) > 1e-3 else 0.0`}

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
    node = ${className}()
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
`;
}
