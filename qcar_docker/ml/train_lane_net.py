#!/usr/bin/env python3
"""Train a tiny lane-segmentation network and export it to ONNX for the Lane Detection block.

Input: 1x3x120x160 RGB in 0..1. Output: 1x1x120x160 lane probability.
Needs PyTorch, which is deliberately NOT in the ROS image (it is only for training):
  pip install torch==2.4.1 onnx==1.16.2 --extra-index-url https://download.pytorch.org/whl/cpu

  python3 train_lane_net.py --data lane_data.npz --out lane_net.onnx --epochs 14

Fine-tuning from an earlier run: add --init lane_net.pt
"""
import argparse
import os
import time

import numpy as np
import torch
from torch import nn


def block(a, b):
    return nn.Sequential(
        nn.Conv2d(a, b, 3, padding=1, bias=False), nn.BatchNorm2d(b), nn.ReLU(inplace=True),
        nn.Conv2d(b, b, 3, padding=1, bias=False), nn.BatchNorm2d(b), nn.ReLU(inplace=True),
    )


class LaneNet(nn.Module):
    """A small U-Net: small enough to run on a shared CPU, a few ms per frame."""

    def __init__(self, c=8):
        super().__init__()
        self.e1, self.e2, self.e3, self.e4 = block(3, c), block(c, 2 * c), block(2 * c, 4 * c), block(4 * c, 8 * c)
        self.pool = nn.MaxPool2d(2)
        self.up = nn.Upsample(scale_factor=2, mode='bilinear', align_corners=False)
        self.d3, self.d2, self.d1 = block(12 * c, 4 * c), block(6 * c, 2 * c), block(3 * c, c)
        self.head = nn.Conv2d(c, 1, 1)

    def forward(self, x):
        e1 = self.e1(x)
        e2 = self.e2(self.pool(e1))
        e3 = self.e3(self.pool(e2))
        e4 = self.e4(self.pool(e3))
        d3 = self.d3(torch.cat([self.up(e4), e3], 1))
        d2 = self.d2(torch.cat([self.up(d3), e2], 1))
        d1 = self.d1(torch.cat([self.up(d2), e1], 1))
        return self.head(d1)


class Exported(nn.Module):
    """What ships: probabilities, so the ROS node needs no knowledge of the training."""

    def __init__(self, net):
        super().__init__()
        self.net = net

    def forward(self, x):
        return torch.sigmoid(self.net(x))


def loss_fn(logits, y):
    bce = nn.functional.binary_cross_entropy_with_logits(logits, y)
    p = torch.sigmoid(logits)
    dice = 1 - (2 * (p * y).sum((1, 2, 3)) + 1) / (p.sum((1, 2, 3)) + y.sum((1, 2, 3)) + 1)
    return bce + dice.mean()


def batches(images, masks, idx, size, flip):
    for s in range(0, len(idx) - size + 1, size):
        b = np.sort(idx[s:s + size])
        x = torch.from_numpy(images[b].transpose(0, 3, 1, 2).astype(np.float32) / 255.0)
        y = torch.from_numpy(masks[b][:, None].astype(np.float32))
        yield x, y


def iou_of(net, images, masks, idx, size=64):
    net.eval()
    inter = union = 0
    with torch.no_grad():
        for x, y in batches(images, masks, idx, size, False):
            p = net(x) > 0
            inter += (p & (y > 0.5)).sum().item()
            union += (p | (y > 0.5)).sum().item()
    return inter / max(1, union)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', required=True)
    ap.add_argument('--out', default='lane_net.onnx')
    ap.add_argument('--epochs', type=int, default=14)
    ap.add_argument('--batch', type=int, default=32)
    ap.add_argument('--lr', type=float, default=2e-3)
    ap.add_argument('--threads', type=int, default=8)
    ap.add_argument('--init', help='.pt weights to continue from (fine-tuning)')
    a = ap.parse_args()
    torch.manual_seed(1)
    torch.set_num_threads(a.threads)

    d = np.load(a.data)
    images, masks, val = d['images'], d['masks'], d['val']
    train_idx, val_idx = np.flatnonzero(~val), np.flatnonzero(val)
    print(f'{len(train_idx)} training, {len(val_idx)} validation frames', flush=True)

    net = LaneNet()
    if a.init:
        net.load_state_dict(torch.load(a.init))
    print(f'{sum(p.numel() for p in net.parameters()):,} parameters', flush=True)
    opt = torch.optim.AdamW(net.parameters(), lr=a.lr, weight_decay=1e-4)
    steps = a.epochs * (len(train_idx) // a.batch)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=a.lr, total_steps=max(1, steps))
    best, best_state = -1.0, None
    rng = np.random.default_rng(1)
    for ep in range(a.epochs):
        net.train()
        t0, total, n = time.time(), 0.0, 0
        for x, y in batches(images, masks, rng.permutation(train_idx), a.batch, True):
            opt.zero_grad()
            loss = loss_fn(net(x), y)
            loss.backward()
            opt.step()
            sched.step()
            total += loss.item()
            n += 1
        iou = iou_of(net, images, masks, val_idx)
        print(f'epoch {ep + 1:2d}/{a.epochs}  loss {total / max(1, n):.3f}  IoU on unseen lanes {iou:.3f}  '
              f'{time.time() - t0:.0f} s', flush=True)
        if iou > best:
            best, best_state = iou, {k: v.clone() for k, v in net.state_dict().items()}

    net.load_state_dict(best_state)
    torch.save(best_state, os.path.splitext(a.out)[0] + '.pt')
    net.eval()
    torch.onnx.export(Exported(net), torch.zeros(1, 3, 120, 160), a.out, opset_version=13,
                      input_names=['image'], output_names=['lane'])
    print(f'best IoU on unseen lanes {best:.3f}; wrote {a.out} ({os.path.getsize(a.out) / 1024:.0f} KB)')


if __name__ == '__main__':
    main()
