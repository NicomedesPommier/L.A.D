"""One steering-calibration round on the QCar (run inside lad_qcar).
Holds the car still (gyro bias), drives straight with steering = OFFSET at SPEED for DURATION s,
stops, and records IMU / encoder / commands. Always sends a stop at the end (the hardware holds
the last command). Refuses to start if anything else publishes motor commands.
usage: python3 steer_round.py <offset rad> <speed m/s> <duration s> <out.json>"""
import json, math, signal, sys, threading, time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState
from qcar2_interfaces.msg import MotorCommands

OFFSET, SPEED, DUR, OUT = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
assert abs(OFFSET) <= 0.5 and 0 < SPEED <= 0.25 and 0 < DUR <= 5, 'limits: |offset|<=0.5, speed<=0.25, duration<=5'
PRE, POST = 2.0, 1.5

def _stop(*_):
    raise KeyboardInterrupt

rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
signal.signal(signal.SIGINT, _stop); signal.signal(signal.SIGTERM, _stop)
n = rclpy.create_node('steer_round')
pub = n.create_publisher(MotorCommands, '/qcar2_motor_speed_cmd', 10)
imu, joint, cmds = [], [], []
t0 = time.monotonic()
n.create_subscription(Imu, '/qcar2_imu', lambda m: imu.append((time.monotonic() - t0, m.angular_velocity.z)), 50)
n.create_subscription(JointState, '/qcar2_joint', lambda m: joint.append((time.monotonic() - t0, m.velocity[0] if m.velocity else 0.0)), 50)
ex = SingleThreadedExecutor(); ex.add_node(n)
threading.Thread(target=ex.spin, daemon=True).start()

def send(v):
    m = MotorCommands(); m.motor_names = ['steering_angle', 'motor_throttle']; m.values = [float(OFFSET), float(v)]
    pub.publish(m); cmds.append((time.monotonic() - t0, OFFSET, v))

try:
    time.sleep(1.0)
    others = n.count_publishers('/qcar2_motor_speed_cmd') - 1
    if others > 0:
        print(f'ABORT: {others} other node(s) publish /qcar2_motor_speed_cmd - stop them first'); raise SystemExit(2)
    if not imu or not joint:
        print('ABORT: no /qcar2_imu or /qcar2_joint - is the bringup running?'); raise SystemExit(2)
    imu.clear(); joint.clear(); t_start = time.monotonic()
    while time.monotonic() - t_start < PRE:            # still: steering set, speed 0 (gyro bias)
        send(0.0); time.sleep(0.05)
    t_drive = time.monotonic()
    while time.monotonic() - t_drive < DUR:
        send(SPEED); time.sleep(0.05)
    t_end = time.monotonic()
    while time.monotonic() - t_end < POST:
        send(0.0); time.sleep(0.05)
except KeyboardInterrupt:
    print('interrupted')
finally:
    signal.signal(signal.SIGINT, signal.SIG_IGN); signal.signal(signal.SIGTERM, signal.SIG_IGN)
    for _ in range(5):
        m = MotorCommands(); m.motor_names = ['steering_angle', 'motor_throttle']; m.values = [float(OFFSET), 0.0]
        pub.publish(m); time.sleep(0.02)
    json.dump({'offset': OFFSET, 'speed': SPEED, 'duration': DUR, 'imu': imu, 'joint': joint, 'cmds': cmds}, open(OUT, 'w'))
    print('car stopped; data saved', OUT, len(imu), 'imu', len(joint), 'joint')
    ex.shutdown(); n.destroy_node(); rclpy.shutdown()
