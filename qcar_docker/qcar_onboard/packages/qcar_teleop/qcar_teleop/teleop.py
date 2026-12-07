#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# QCar2 Keyboard Teleop  →  /qcar2_motor_speed_cmd (qcar2_interfaces/MotorCommands)
#   W / S (or ↑ ↓)  speed + / -  in steps of 0.05 m/s   (max 0.3 m/s, negative = reverse)
#   A / D (or ← →)  steer left / right in steps of 0.05 rad (max 0.4 rad)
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
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from qcar2_interfaces.msg import MotorCommands

PUBLISH_HZ = 20
CPS_TO_MPS = 0.000006865916376933291   # motor encoder counts/s -> m/s (Quanser's pal qcar_config)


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


class QcarTeleop(Node):
    def __init__(self):
        super().__init__('qcar_teleop')
        self.declare_parameter('max_throttle', 0.3)   # m/s
        self.declare_parameter('max_steering', 0.4)   # rad (physical limit ~0.5)
        self.declare_parameter('speed_step',   0.05)   # m/s per key press
        self.declare_parameter('steer_step',   0.05)   # rad per key press
        self.declare_parameter('steer_offset', -0.115)   # rad, this car's trim (Steering Calibration)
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
        # Live tuning: `ros2 param set` / the Params widget update these in place.
        self.add_on_set_parameters_callback(live_params(self, {
            'max_throttle': ('max_throttle', lambda v: abs(float(v))),
            'max_steering': ('max_steering', lambda v: min(0.5, abs(float(v)))),
            'speed_step': ('speed_step', float),
            'steer_step': ('steer_step', float),
            'steer_offset': ('steer_offset', float),
        }))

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
    node = QcarTeleop()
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
