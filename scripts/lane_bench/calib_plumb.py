# Camera calibration from a screen recording of LAD's Viz tab (2026-11-24: CSI front widget).
# X0..Y1 below = where the camera image sits in the recording (find it again for a new
# recording/layout). Results that day: equidistant f = 318.86 px fits (plumb-line),
# the front camera points 2.6 deg up -> Surround BEV pose_front tilt -2.6.
"""Plumb-line estimate of the QCar CSI front camera's focal length from the screen recording.

Straight 3-D edges (walls, pillars, door frames, ceiling strips) are curved by the fisheye.
Undistort with a candidate equidistant focal length f (r = f·θ) to a pinhole view and count
long straight edge segments (Hough): the right f straightens the most.
"""
import sys

import cv2
import numpy as np

VIDEO = sys.argv[1]
OUT = sys.argv[2]
X0, X1, Y0, Y1 = 45, 583, 427, 696          # front camera image inside the recording
W, H = 820, 410                              # the camera's native stream size
CX, CY = 401.34, 201.5                       # Quanser's principal point
FY_FX = 312.14 / 318.86                      # Quanser's aspect

cap = cv2.VideoCapture(VIDEO)
frames = []
for t in (3, 8, 35, 45, 55, 62, 89, 96, 104, 110, 118, 123, 15, 25, 70, 80):
    cap.set(1, int(t * 30))
    ok, fr = cap.read()
    if ok:
        frames.append(cv2.resize(fr[Y0:Y1, X0:X1], (W, H), interpolation=cv2.INTER_CUBIC))


def maps(f, k1=0.0, fout=260.0, ow=1100, oh=560, cx=CX, cy=CY):
    u, v = np.meshgrid(np.arange(ow, dtype=np.float64), np.arange(oh, dtype=np.float64))
    xn, yn = (u - ow / 2) / fout, (v - oh / 2) / fout
    rn = np.sqrt(xn * xn + yn * yn)
    th = np.arctan(rn)
    rd = th * (1 + k1 * th * th)
    s = np.where(rn > 1e-9, rd / np.maximum(rn, 1e-9), 1.0)
    mx = (cx + f * s * xn).astype(np.float32)
    my = (cy + f * FY_FX * s * yn).astype(np.float32)
    return mx, my


def score(f, k1=0.0, cx=CX, cy=CY, save=None):
    mx, my = maps(f, k1, cx=cx, cy=cy)
    total = 0.0
    for i, img in enumerate(frames):
        und = cv2.remap(img, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        valid = cv2.remap(np.full((H, W), 255, np.uint8), mx, my, cv2.INTER_NEAREST, borderValue=0)
        g = cv2.GaussianBlur(cv2.cvtColor(und, cv2.COLOR_BGR2GRAY), (3, 3), 0)
        e = cv2.Canny(g, 60, 150)
        e[cv2.erode(valid, np.ones((7, 7), np.uint8)) == 0] = 0   # not the image border
        segs = cv2.HoughLinesP(e, 1, np.pi / 360, 60, minLineLength=110, maxLineGap=3)
        if segs is not None:
            segs = np.asarray(segs).reshape(-1, 4)
            L = np.hypot(segs[:, 2] - segs[:, 0], segs[:, 3] - segs[:, 1])
            total += float(np.sum(L ** 1.5)) / 1000.0              # reward LONG lines
            if save is not None and i < 6:
                vis = und.copy()
                for x1, y1, x2, y2 in segs.astype(int):
                    cv2.line(vis, (x1, y1), (x2, y2), (0, 0, 255), 2)
                cv2.imwrite(f'{save}_{i}.jpg', vis)
    return total


print('frames', len(frames))
print('equidistant focal length sweep (Quanser: 318.9):')
res = []
for f in range(220, 500, 15):
    s = score(f)
    res.append((s, f))
    print(f'  f {f:4d}  straight-edge score {s:8.1f}')
best = max(res)[1]
fine = [(score(f), f) for f in np.arange(best - 14, best + 15, 4)]
best = max(fine)[1]
print('best f (fine):', best, [(round(s, 1), int(f)) for s, f in fine])
print('with a cubic term k1 at that f:')
for k1 in (-0.15, -0.08, 0.0, 0.08, 0.15):
    print(f'  k1 {k1:+.2f}  score {score(best, k1):8.1f}')
score(best, save=f'{OUT}/und_best')
score(318.86, save=f'{OUT}/und_quanser')
