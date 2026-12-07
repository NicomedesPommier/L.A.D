// =============================================================================
// steering_calibration.js
// Generator for the `steeringCalibration` RosFlow node ("Steering Calibration").
//
// Every QCar's steering is a little off: a zero steering command doesn't point
// the wheels straight (Quanser documents 0.03–0.09 rad). This node finds YOUR
// car's offset by eye: it holds a steering command on /qcar2_motor_speed_cmd
// while you nudge the offset from the keyboard (or `ros2 param set`) until the
// wheels look straight — optionally rolling slowly to check it drives straight.
// The result goes into the Vehicle Interface block's "Steering offset", which
// adds it to every steering command sent to the real car.
//
//   command to the car: steering_angle = angle + offset,  motor_throttle = throttle
//   also publishes the offset on /qcar2_steer_offset, so the digital twin
//   subtracts it and keeps showing the intended steering.
//
// Run it in the QCar terminal (it needs the keyboard):  ros2 run <pkg> <exe>
// =============================================================================

import {
  pascalCase, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

export function generateSteeringCalibrationCode(d) {
  if (!d) return "";
  const {
    nodeName    = "steering_calibration",
    motorTopic  = "/qcar2_motor_speed_cmd",
    offsetTopic = "/qcar2_steer_offset",
    offset      = 0.0,
    fineStep    = 0.005,
    coarseStep  = 0.02,
    maxThrottle = 0.2,
  } = d;
  const className = pascalCase(nodeName);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Steering Calibration — find how many rad the QCar's wheels are off straight
#   sends ${motorTopic}: steering_angle = angle + offset, motor_throttle = throttle
#   publishes the offset on ${offsetTopic} (the digital twin subtracts it)
# Keys:  a / d   offset −/+ ${fineStep} rad      A / D   −/+ ${coarseStep} rad
#        w / s   roll forward / slower (max ${maxThrottle} m/s)   SPACE  stop rolling
#        0       offset back to 0                  q      quit (prints the offset)
# Steering is positive to the LEFT: if the wheels point (or the car pulls) RIGHT,
# increase the offset. Then put the value in Vehicle Interface → Steering offset.
# =============================================================================

import curses
import math
import signal
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
${LIVE_PARAMS_IMPORT_PY}
from std_msgs.msg import Float32
from qcar2_interfaces.msg import MotorCommands


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')
        self.declare_parameter('motor_topic',  '${motorTopic}')
        self.declare_parameter('offset_topic', '${offsetTopic}')
        self.declare_parameter('offset',       ${pyFloat(offset, 0.0)})        # rad, the value you're looking for
        self.declare_parameter('angle',        0.0)        # rad, test angle (0 = straight ahead)
        self.declare_parameter('throttle',     0.0)        # m/s, 0 = wheels still
        self.declare_parameter('max_throttle', ${pyFloat(maxThrottle, 0.2)})        # m/s
        self.declare_parameter('fine_step',    ${pyFloat(fineStep, 0.005)})      # rad per a / d
        self.declare_parameter('coarse_step',  ${pyFloat(coarseStep, 0.02)})       # rad per A / D

        gp = lambda n: self.get_parameter(n).value
        self.offset, self.angle = float(gp('offset')), float(gp('angle'))
        self.max_throttle = abs(float(gp('max_throttle')))
        self.throttle = self._clamp_throttle(gp('throttle'))
        self.fine, self.coarse = float(gp('fine_step')), float(gp('coarse_step'))
        self._motor = self.create_publisher(MotorCommands, gp('motor_topic'), 10)
        self._offset_pub = self.create_publisher(Float32, gp('offset_topic'), 10)
        self.create_timer(0.05, self.send)          # 20 Hz: the car keeps the last command

${liveParamsInitPy({
    offset:   ["'offset'", "float"],
    angle:    ["'angle'", "float"],
    throttle: ["'throttle'", "self._clamp_throttle"],
  })}

    def _clamp_throttle(self, v):
        return max(0.0, min(self.max_throttle, float(v)))

    def send(self, stop=False):
        m = MotorCommands()
        m.motor_names = ['steering_angle', 'motor_throttle']
        m.values = [float(self.angle + self.offset), 0.0 if stop else float(self.throttle)]
        self._motor.publish(m)
        self._offset_pub.publish(Float32(data=float(self.offset)))

    def run(self, scr):
        curses.cbreak()
        scr.nodelay(True)
        scr.keypad(True)
        while rclpy.ok():
            k = scr.getch()
            if k == ord('q'):
                break
            elif k == ord('a'):
                self.offset -= self.fine
            elif k == ord('d'):
                self.offset += self.fine
            elif k == ord('A'):
                self.offset -= self.coarse
            elif k == ord('D'):
                self.offset += self.coarse
            elif k == ord('0'):
                self.offset = 0.0
            elif k == ord('w'):
                self.throttle = self._clamp_throttle(self.throttle + 0.05)
            elif k == ord('s'):
                self.throttle = self._clamp_throttle(self.throttle - 0.05)
            elif k == ord(' '):
                self.throttle = 0.0
            scr.erase()
            scr.addstr(0, 0, 'QCar Steering Calibration')
            scr.addstr(2, 0, f'  offset   : {self.offset:+.3f} rad  ({math.degrees(self.offset):+.2f} deg)')
            scr.addstr(3, 0, f'  angle    : {self.angle:+.3f} rad   ->  command sent {self.angle + self.offset:+.3f} rad')
            scr.addstr(4, 0, f'  throttle : {self.throttle:.2f} m/s')
            scr.addstr(6, 0, '  a/d  offset -/+ fine     A/D  -/+ coarse     0  offset = 0')
            scr.addstr(7, 0, '  w/s  roll faster/slower  SPACE  stop          q  quit')
            scr.addstr(9, 0, '  + steers LEFT: wheels point right -> increase the offset.')
            scr.refresh()
            time.sleep(0.05)


def _stop_signal(*_):
    raise KeyboardInterrupt


def main(args=None):
    # Own signal handling, so the stop below is always sent (the QCar keeps its last command).
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _stop_signal)
    signal.signal(signal.SIGTERM, _stop_signal)
    node = ${className}()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()   # timers + live params
    try:
        curses.wrapper(node.run)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.throttle = 0.0
        for _ in range(3):
            node.send(stop=True)
            time.sleep(0.02)
        print(f'\\nSteering offset: {node.offset:+.3f} rad ({math.degrees(node.offset):+.2f} deg)')
        print(f'Put it in the Vehicle Interface block -> "Steering offset (rad)" = {node.offset:.3f}')
        print(f'or live:  ros2 param set /vehicle_interface steer_offset {node.offset:.3f}')
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
