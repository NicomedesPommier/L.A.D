"""Offline bench for lane_drive's camera pipeline: no ROS, no Docker, no QCar.

Runs the GENERATED Surround BEV and BEV Lane Detection nodes with a stand-in rclpy,
feeds them the four fisheye views that fake_world.render draws for a KNOWN car pose
(LAD's mat: grey road, white lines, white floor, glare), and prints what they measure
next to the truth. Annotated lane images go to <out dir>.

    python scripts/lane_bench/bench_offline.py [<package node dir>] [<out dir>] [<other bev_lane.py>]

<package node dir> defaults to qcar_docker/qcar_onboard/packages/lane_drive/lane_drive
(regenerate it from the blocks first); pass another bev_lane.py to compare two detectors.
Env: BENCH_MAT=lad|sdcs (scene), see fake_world.py for ROAD_V / FLOOR_GAP.
"""
import json
import math
import os
import sys
import types

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
GEN = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, '..', '..', 'qcar_docker', 'qcar_onboard', 'packages',
                                                        'lane_drive', 'lane_drive')
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, 'out')
OTHER = sys.argv[3] if len(sys.argv) > 3 else None
os.makedirs(OUT, exist_ok=True)


# ── a stand-in for rclpy and the message packages ────────────────────────────
def mod(name, **kw):
    m = types.ModuleType(name)
    m.__dict__.update(kw)
    sys.modules[name] = m
    return m


class Msg:
    def __init__(self, **k):
        self.__dict__.update(k)


class Header:
    def __init__(self):
        self.stamp, self.frame_id = None, ''


class Image:
    def __init__(self):
        self.header = Header()
        self.height = self.width = self.step = 0
        self.encoding, self.data = '', b''


class CompressedImage:
    def __init__(self, data=b''):
        self.header, self.format, self.data = Header(), 'jpeg', data


class P:
    def __init__(self, v):
        self.value = v


class Pub:
    def __init__(self, topic):
        self.topic, self.msgs, self.subs = topic, [], 1

    def publish(self, m):
        self.msgs.append(m)

    def get_subscription_count(self):
        return self.subs


class Logger:
    def info(self, *a, **k): pass
    def warn(self, *a, **k): pass
    warning = warn
    def error(self, *a, **k): print('ERROR', *a)


class Node:
    def __init__(self, name):
        self.p, self.subs, self.pubs = {}, {}, {}

    def declare_parameter(self, n, v):
        self.p[n] = v

    def get_parameter(self, n):
        return P(self.p[n])

    def create_subscription(self, t, topic, cb, q):
        self.subs[topic] = cb

    def create_publisher(self, t, topic, q):
        self.pubs[topic] = Pub(topic)
        return self.pubs[topic]

    def create_timer(self, *a):
        pass

    def get_logger(self):
        return Logger()

    def add_on_set_parameters_callback(self, cb):
        self.cb = cb

    def count_publishers(self, t):
        return 1

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: None))


mod('rclpy', init=lambda **k: None, ok=lambda: True)
mod('rclpy.node', Node=Node)
mod('rclpy.executors', ExternalShutdownException=Exception)
mod('rclpy.qos', QoSProfile=lambda **k: None, DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1),
    ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1))
mod('rcl_interfaces')
mod('rcl_interfaces.msg', SetParametersResult=Msg)
mod('sensor_msgs')
mod('sensor_msgs.msg', Image=Image, CompressedImage=CompressedImage)
mod('std_msgs')
mod('std_msgs.msg', String=lambda data='': Msg(data=data))
mod('nav_msgs'); mod('nav_msgs.msg', Odometry=Msg, Path=Msg)
mod('geometry_msgs'); mod('geometry_msgs.msg', PoseStamped=Msg)


def load(path):
    m = types.ModuleType(os.path.basename(path))
    exec(compile(open(path, encoding='utf-8').read(), path, 'exec'), m.__dict__)
    return m, next(v for v in m.__dict__.values() if isinstance(v, type) and issubclass(v, Node) and v is not Node)


fw, _ = load(os.path.join(HERE, 'fake_world.py'))
_, Bev = load(os.path.join(GEN, 'surround_bev.py'))
_, LaneNew = load(os.path.join(GEN, 'bev_lane.py'))
LaneOld = load(OTHER)[1] if OTHER else None


def decode(msg):
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    return a.reshape(msg.height, msg.width, -1) if msg.encoding != 'mono8' else a


def run(off, head_deg, frames=8):
    head = math.radians(head_deg)
    jpgs = {c: fw.render(c, off, head) for c in fw.POSES}
    bev = Bev()
    if os.environ.get('BENCH_WB'):                    # auto | fixed | off (Surround BEV white balance)
        bev.wb_mode = os.environ['BENCH_WB']
    for c, j in jpgs.items():
        bev._on_frame(c, CompressedImage(j))
    bev._tick()
    bev_img = bev.pubs['/bev/image'].msgs[-1]
    info = bev._info_pub.msgs[-1]
    valid = bev._valid_pub.msgs[-1] if hasattr(bev, '_valid_pub') else None
    res = {}
    for name, cls in (('old', LaneOld), ('new', LaneNew)):
        if cls is None:
            continue
        lane = cls()
        lane._on_info(info)
        if valid is not None and '/bev/valid' in lane.subs:
            lane._on_valid(valid)
        for _ in range(frames):                       # the same frame repeatedly: the prior settles
            lane._on_bev(bev_img)
        obs = json.loads(lane._obs_pub.msgs[-1].data)
        res[name] = obs
        if lane._img_pub.msgs:
            cv2.imwrite(os.path.join(OUT, f'{name}_o{off}_h{head_deg}.png'), decode(lane._img_pub.msgs[-1]))
    return res


cases = [(0.0, 0), (0.05, 5), (-0.06, -6), (0.09, 0), (-0.03, 10), (0.07, -8), (-0.11, -12)]
for road_v, gap in (('72', '0.03'), ('72', '0.0'), ('160', '0.03'), ('160', '0.0')):
    os.environ['FLOOR_GAP'] = gap
    os.environ['ROAD_V'] = road_v
    os.environ['MAT'] = os.environ.get('BENCH_MAT', 'lad')
    print(f'== {os.environ["MAT"]} mat, road brightness {road_v}, floor {gap} m past the edge line')
    print(f'   {"true":>16} | {"other detector" if OTHER else "":>30} | {"package detector":>30}')
    for off, hd in cases:
        r = run(off, hd)
        cells = []
        for k in ('old', 'new'):
            if k not in r:
                cells.append('')
                continue
            o = r[k]
            if o['valid']:
                cells.append(f'{o["offset"] * 100:+5.1f} cm {math.degrees(o["heading"]):+5.1f}° '
                             f'(err {(o["offset"] - off) * 100:+4.1f} cm)')
            else:
                cells.append(f'not valid: {o.get("why") or "?"}'[:30])
        print(f'   {off * 100:+5.1f} cm {hd:+4d}°  | {cells[0]:>30} | {cells[1]:>30}')
