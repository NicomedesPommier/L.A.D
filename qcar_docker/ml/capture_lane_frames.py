#!/usr/bin/env python3
"""Record front-camera frames from the running browser sim, each with the car's pose.

Drive around while it runs. make_lane_dataset.py --real labels the frames from the map,
which is how the network learns the sim's real lighting. Read-only: it only subscribes.

  python3 capture_lane_frames.py /ws_<canvas id with underscores> frames/ --count 300
"""
import argparse
import json
import math
import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


class Capture(Node):
    def __init__(self, ns, out, count, every):
        super().__init__('lane_frame_capture')
        self.out, self.count, self.every = out, count, every
        self.pose, self.last, self.meta = None, 0.0, []
        self.create_subscription(Odometry, f'{ns}/odom', self.odom, 10)
        self.create_subscription(CompressedImage, f'{ns}/camera/csi_front/image/compressed', self.image, 10)

    def odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, 2 * math.atan2(q.z, q.w))

    def image(self, msg):
        now = time.monotonic()
        if self.pose is None or now - self.last < self.every or len(self.meta) >= self.count:
            return
        self.last = now
        name = f'{len(self.meta):05d}.jpg'
        with open(os.path.join(self.out, name), 'wb') as f:
            f.write(bytes(msg.data))
        self.meta.append({'file': name, 'x': self.pose[0], 'y': self.pose[1], 'yaw': self.pose[2]})
        if len(self.meta) % 25 == 0:
            self.get_logger().info(f'{len(self.meta)}/{self.count} frames')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('namespace')
    ap.add_argument('out')
    ap.add_argument('--count', type=int, default=300)
    ap.add_argument('--every', type=float, default=0.5, help='seconds between saved frames')
    ap.add_argument('--timeout', type=float, default=600.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    node = Capture(a.namespace.rstrip('/'), a.out, a.count, a.every)
    start = time.monotonic()
    try:
        while rclpy.ok() and len(node.meta) < a.count and time.monotonic() - start < a.timeout:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    with open(os.path.join(a.out, 'meta.json'), 'w') as f:
        json.dump(node.meta, f)
    print(f'saved {len(node.meta)} frames to {a.out}')
    if not node.meta:
        print('no frames: is the simulation tab open and in front? (a hidden tab stops rendering)')


if __name__ == '__main__':
    main()
