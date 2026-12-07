#!/usr/bin/env python3
"""Auto-labelled lane dataset: the map knows where the lane is, so no one has to draw masks.

Two sources, both labelled by projecting the Lanelet2 map into the camera:
  * rendered: random poses on every lane, seen through lane_sim.py (default)
  * --real DIR: frames recorded from the browser sim by capture_lane_frames.py

Output: an .npz with images (N, H, W, 3 RGB uint8), masks (N, H, W uint8 0/1) and
val (N bool). Lanes in --holdout never appear in training, so validation measures
lanes the network has not seen.

Run in the ROS image (needs lanelet2 + cv2):
  python3 make_lane_dataset.py --map /maps/sdcs_city.yaml --floor sdcs_cityscape.png \
      --out lane_data.npz --count 6000
"""
import argparse
import glob
import json
import math
import os

import cv2
import numpy as np

import lane_sim as L
from lad_maps.map_io import load_map
from lad_maps.routing import centerline_xy

NET_W, NET_H = 160, 120     # network input (half the camera's resolution)


def augment(frame, rng):
    """Lighting and surface variety: the real sim's look is not exactly the floor image's."""
    f = frame.astype(np.float32)
    f *= rng.uniform(0.55, 1.55)                                 # sun / exposure
    f = (f - 110) * rng.uniform(0.75, 1.25) + 110                # contrast
    f *= rng.uniform(0.9, 1.1, size=3)                           # white balance
    if rng.random() < 0.5:                                       # cast shadow across the road
        h, w = f.shape[:2]
        p1, p2 = (rng.uniform(0, w), rng.uniform(h / 2, h)), (rng.uniform(0, w), rng.uniform(h / 2, h))
        shade = np.ones((h, w), np.float32)
        a, b = p2[1] - p1[1], p1[0] - p2[0]
        yy, xx = np.mgrid[0:h, 0:w]
        shade[(a * (xx - p1[0]) + b * (yy - p1[1])) > 0] = rng.uniform(0.5, 0.85)
        f *= cv2.GaussianBlur(shade, (15, 15), 0)[..., None]
    f += rng.normal(0, rng.uniform(0, 6), f.shape)               # sensor noise
    f = np.clip(f, 0, 255).astype(np.uint8)
    q = int(rng.integers(55, 95))                                # the sim publishes JPEG
    return cv2.imdecode(cv2.imencode('.jpg', f, [cv2.IMWRITE_JPEG_QUALITY, q])[1], cv2.IMREAD_COLOR)


def add_clutter(frame, rng):
    """Objects standing on the road or beyond it (cars, walkers, buildings) are not lane."""
    h, w = frame.shape[:2]
    for _ in range(int(rng.integers(0, 3))):
        bw, bh = int(rng.integers(8, 70)), int(rng.integers(10, 80))
        x0, y0 = int(rng.integers(0, w)), int(rng.integers(h // 2 - bh // 2, h - bh // 2))
        frame[y0:y0 + bh, x0:x0 + bw] = rng.integers(20, 235, size=3)
    return frame


def to_net(frame, mask):
    img = cv2.cvtColor(cv2.resize(frame, (NET_W, NET_H), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
    lab = cv2.resize(mask, (NET_W, NET_H), interpolation=cv2.INTER_AREA) > 127
    return img, lab.astype(np.uint8)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', default='/maps/sdcs_city.yaml')
    ap.add_argument('--floor', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--count', type=int, default=6000)
    ap.add_argument('--real', help='directory from capture_lane_frames.py (frames + poses)')
    ap.add_argument('--real-copies', type=int, default=4, help='augmented copies of each recorded frame')
    ap.add_argument('--holdout', default='3,11,19,27,35,40', help='car-lane indices kept out of training')
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()

    m = load_map(a.map)
    floor = L.load_floor(a.floor)
    rng = np.random.default_rng(a.seed)
    cars = [ll for ll in m.lmap.laneletLayer if m.rules.canPass(ll)]
    held = {int(v) for v in a.holdout.split(',') if v}
    lanes = [(i, centerline_xy(ll)) for i, ll in enumerate(cars)]

    images, masks, val = [], [], []
    for n in range(a.count):
        i, c = lanes[int(rng.integers(len(lanes)))]
        k = int(rng.integers(0, max(1, len(c) - 1)))
        k2 = min(k + 1, len(c) - 1)
        k1 = max(0, k2 - 1)
        t = math.atan2(c[k2, 1] - c[k1, 1], c[k2, 0] - c[k1, 0])
        off, dyaw = rng.uniform(-0.1, 0.1), rng.uniform(-0.35, 0.35)
        x, y, yaw = c[k, 0] + off * math.sin(t), c[k, 1] - off * math.cos(t), t + dyaw
        pitch = math.radians(rng.uniform(-1.5, 1.5))     # the body rocks when it brakes
        sky = tuple(int(v) for v in rng.integers(60, 255, size=3))
        frame = L.render(floor, x, y, yaw, sky=sky, pitch=pitch)
        ego = L.ego_lanelets(m.lmap, m.graph, m.rules, x, y, yaw)
        mask = L.lane_mask(ego, x, y, yaw, pitch=pitch)
        img, lab = to_net(augment(add_clutter(frame, rng), rng), mask)
        images.append(img)
        masks.append(lab)
        val.append(i in held)
        if n % 1000 == 0:
            print(f'rendered {n}/{a.count}', flush=True)

    if a.real:
        meta = json.load(open(os.path.join(a.real, 'meta.json')))
        for r in meta:
            frame = cv2.imread(os.path.join(a.real, r['file']))
            if frame is None or frame.shape[:2] != (L.H, L.W):
                continue
            ego = L.ego_lanelets(m.lmap, m.graph, m.rules, r['x'], r['y'], r['yaw'])
            mask = L.lane_mask(ego, r['x'], r['y'], r['yaw'])
            for _ in range(a.real_copies):
                img, lab = to_net(augment(frame.copy(), rng), mask)
                images.append(img)
                masks.append(lab)
                val.append(False)
        print(f'added {len(meta)} recorded frames x{a.real_copies}')

    images, masks, val = np.stack(images), np.stack(masks), np.array(val)
    np.savez_compressed(a.out, images=images, masks=masks, val=val)
    print(f'{a.out}: {len(images)} frames ({int(val.sum())} validation, on unseen lanes), '
          f'lane covers {masks.mean() * 100:.0f}% of the pixels')


if __name__ == '__main__':
    main()
