// QCar2-specific code generators.
//
// QCar2 Teleop — keyboard driving of the PHYSICAL QCar (run it in the QCar terminal).
// Two rules of Quanser's hardware node (qcar2_hardware.cpp, motor_command_callback)
// shape this code:
//   1. It reads MotorCommands BY POSITION — values[0] is always the steering angle
//      (rad) and values[1] the speed (m/s); motor_names are only checked to exist.
//      The names must therefore be sent in exactly this order:
//        ['steering_angle', 'motor_throttle']
//      (an earlier version sent ['motor_throttle', 'steering_angle'], so A/D drove
//      the car and W/S turned the wheels).
//   2. It HOLDS the last command. The node owns SIGINT/SIGTERM (rclpy's handler would
//      shut ROS down before the stop could be sent) and always sends a stop on exit.
// The steering offset (Steering Calibration block) is added like the Vehicle
// Interface does and published on /qcar2_steer_offset, so the digital twin
// subtracts it again.
// It also shows the distance the wheel encoder measured since R (same conversion as
// the QCar Odometry block): drive a distance measured on the mat with a tape, then
// QCar Odometry's speed_scale = real distance ÷ encoder distance.

import { pascalCase, pyFloat, LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy } from "./utils";
import { QCAR2_CPS_TO_MPS } from "./qcar_odometry";

export function generateQCarTeleopCode(d) {
  if (!d) return "";

  const {
    nodeName    = "qcar_teleop",
    throttleMax = 0.3,
    steeringMax = 0.4,
    speedStep   = 0.05,
    steerStep   = 0.05,
    steerOffset = 0.0,
  } = d;

  const className = pascalCase(nodeName);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# QCar2 Keyboard Teleop  →  /qcar2_motor_speed_cmd (qcar2_interfaces/MotorCommands)
#   W / S (or ↑ ↓)  speed + / -  in steps of ${speedStep} m/s   (max ${throttleMax} m/s, negative = reverse)
#   A / D (or ← →)  steer left / right in steps of ${steerStep} rad (max ${steeringMax} rad)
#   C               wheels straight
#   SPACE           stop (speed 0, wheels straight)
#   R               reset the encoder distance (for calibrating QCar Odometry's speed_scale)
#   Q / Ctrl+C      quit — always sends a stop first (the QCar keeps its last command)
# The car keeps the speed and steering you set until you change them.
# =============================================================================

import curses
import signal
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
${LIVE_PARAMS_IMPORT_PY}
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from qcar2_interfaces.msg import MotorCommands

PUBLISH_HZ = 20
CPS_TO_MPS = ${QCAR2_CPS_TO_MPS}   # motor encoder counts/s -> m/s (Quanser's pal qcar_config)


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')
        self.declare_parameter('max_throttle', ${pyFloat(throttleMax, 0.3)})   # m/s
        self.declare_parameter('max_steering', ${pyFloat(steeringMax, 0.4)})   # rad (physical limit ~0.5)
        self.declare_parameter('speed_step',   ${pyFloat(speedStep, 0.05)})   # m/s per key press
        self.declare_parameter('steer_step',   ${pyFloat(steerStep, 0.05)})   # rad per key press
        self.declare_parameter('steer_offset', ${pyFloat(steerOffset, 0.0)})   # rad, this car's trim (Steering Calibration)
        gp = lambda n: self.get_parameter(n).value
        self.max_throttle, self.max_steering = abs(float(gp('max_throttle'))), abs(float(gp('max_steering')))
        self.speed_step, self.steer_step = float(gp('speed_step')), float(gp('steer_step'))
        self.steer_offset = float(gp('steer_offset'))
        self.throttle = 0.0
        self.steering = 0.0
        self.pub = self.create_publisher(MotorCommands, '/qcar2_motor_speed_cmd', 10)
        self.offset_pub = self.create_publisher(Float32, '/qcar2_steer_offset', 10)
        self.enc_dist = 0.0          # m driven according to the encoder (|v|, forward and back)
        self.enc_speed = 0.0
        self._enc_t = None
        self.create_subscription(JointState, '/qcar2_joint', self._on_joint, 20)
${liveParamsInitPy({
    max_throttle: ["'max_throttle'", "lambda v: abs(float(v))"],
    max_steering: ["'max_steering'", "lambda v: min(0.5, abs(float(v)))"],
    speed_step:   ["'speed_step'", "float"],
    steer_step:   ["'steer_step'", "float"],
    steer_offset: ["'steer_offset'", "float"],
  })}

    def _on_joint(self, msg):
        if not msg.velocity:
            return
        now = time.monotonic()
        self.enc_speed = float(msg.velocity[0]) * CPS_TO_MPS
        if self._enc_t is not None and now - self._enc_t < 0.5:
            self.enc_dist += abs(self.enc_speed) * (now - self._enc_t)
        self._enc_t = now

    def clamp(self, v, lim):
        return max(-lim, min(lim, v))

    def send(self, stop=False):
        if stop:
            self.throttle = self.steering = 0.0
        m = MotorCommands()
        # ORDER MATTERS: the hardware node takes values[0] as steering, values[1] as speed.
        m.motor_names = ['steering_angle', 'motor_throttle']
        m.values = [float(self.clamp(self.steering, self.max_steering) + self.steer_offset),
                    float(self.clamp(self.throttle, self.max_throttle))]
        self.pub.publish(m)
        self.offset_pub.publish(Float32(data=float(self.steer_offset)))

    def run(self, scr):
        curses.cbreak()
        scr.keypad(True)
        scr.nodelay(True)
        period = 1.0 / PUBLISH_HZ
        while rclpy.ok():
            k = scr.getch()
            if k in (ord('q'), ord('Q')):
                break
            elif k in (ord('w'), ord('W'), curses.KEY_UP):
                self.throttle = self.clamp(round(self.throttle + self.speed_step, 3), self.max_throttle)
            elif k in (ord('s'), ord('S'), curses.KEY_DOWN):
                self.throttle = self.clamp(round(self.throttle - self.speed_step, 3), self.max_throttle)
            elif k in (ord('a'), ord('A'), curses.KEY_LEFT):
                self.steering = self.clamp(round(self.steering + self.steer_step, 3), self.max_steering)
            elif k in (ord('d'), ord('D'), curses.KEY_RIGHT):
                self.steering = self.clamp(round(self.steering - self.steer_step, 3), self.max_steering)
            elif k in (ord('c'), ord('C')):
                self.steering = 0.0
            elif k == ord(' '):
                self.throttle = self.steering = 0.0
            elif k in (ord('r'), ord('R')):
                self.enc_dist = 0.0
            self.send()
            scr.erase()
            scr.addstr(0, 0, 'QCar2 Teleop', curses.A_BOLD)
            scr.addstr(2, 2, f'speed    {self.throttle:+.2f} m/s   (max {self.max_throttle:.2f})')
            scr.addstr(3, 2, f'steering {self.steering:+.2f} rad   (max {self.max_steering:.2f}, + = left, trim {self.steer_offset:+.3f})')
            scr.addstr(4, 2, f'encoder  {self.enc_speed:+.3f} m/s   distance {self.enc_dist:.3f} m since R')
            scr.addstr(6, 2, 'W/S speed +/-   A/D steer left/right   C straight   SPACE stop   R reset distance   Q quit')
            scr.addstr(7, 2, 'The car keeps this speed and steering until you change them.')
            scr.addstr(8, 2, 'speed_scale for QCar Odometry = distance measured with a tape / encoder distance.')
            scr.refresh()
            time.sleep(period)


def _stop_signal(*_):
    raise KeyboardInterrupt


def main(args=None):
    # Own signal handling so the stop below is always sent (the QCar keeps its last command).
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _stop_signal)
    signal.signal(signal.SIGTERM, _stop_signal)
    node = ${className}()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()   # live parameters
    try:
        curses.wrapper(node.run)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        for _ in range(3):
            node.send(stop=True)
            time.sleep(0.02)
        print('QCar stopped.')
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
