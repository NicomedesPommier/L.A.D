# Camera calibration from a screen recording of LAD's Viz tab (2026-11-24: CSI front widget).
# X0..Y1 below = where the camera image sits in the recording (find it again for a new
# recording/layout). Results that day: equidistant f = 318.86 px fits (plumb-line),
# the front camera points 2.6 deg up -> Surround BEV pose_front tilt -2.6.
"""Front camera → ground (bird's-eye) from the screen recording, for several tilts.
Same model as Surround BEV: equidistant fisheye f = 318.86, camera 0.093 m high at
x = 0.192 m (URDF), tilt + = down. Grid: 0.15..1.6 m ahead, ±0.6 m sideways, 200 px/m."""
import math
import sys

import cv2
import numpy as np

VIDEO, T = sys.argv[1], [float(t) for t in sys.argv[2].split(',')]
TILTS = [float(x) for x in sys.argv[3].split(',')]
X0, X1, Y0, Y1 = 45, 583, 427, 696
W, H = 820, 410
CX, CY, F = 401.34, 201.5, 318.86
FY = F * 312.14 / 318.86
HC, PX = 0.093, 0.192
PPM, XN, XF, YS = 200, 0.15, 1.6, 0.6

cols, rows = np.meshgrid(np.arange(int(2 * YS * PPM)), np.arange(int((XF - XN) * PPM)))
gx = XF - (rows + 0.5) / PPM
gy = YS - (cols + 0.5) / PPM


def bev(img, tilt_deg):
    p = math.radians(tilt_deg)
    zc = np.array([math.cos(p), 0.0, -math.sin(p)])
    xc = np.array([0.0, -1.0, 0.0])
    yc = np.cross(zc, xc)
    dx, dy, dz = gx - PX, gy, -HC
    X = dx * xc[0] + dy * xc[1] + dz * xc[2]
    Y = dx * yc[0] + dy * yc[1] + dz * yc[2]
    Z = dx * zc[0] + dy * zc[1] + dz * zc[2]
    r = np.sqrt(X * X + Y * Y)
    th = np.arctan2(r, Z)
    rr = np.maximum(r, 1e-9)
    u = (CX + F * th * X / rr).astype(np.float32)
    v = (CY + FY * th * Y / rr).astype(np.float32)
    out = cv2.remap(img, u, v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
    for d in np.arange(0.2, XF, 0.2):                       # 20 cm grid
        rr_ = int((XF - d) * PPM)
        cv2.line(out, (0, rr_), (out.shape[1], rr_), (90, 90, 90), 1)
    for s in np.arange(-0.6, 0.61, 0.2):
        cc = int((YS - s) * PPM)
        cv2.line(out, (cc, 0), (cc, out.shape[0]), (90, 90, 90), 1)
    cv2.putText(out, f'tilt {tilt_deg:+.1f} deg', (6, 22), 0, 0.6, (0, 0, 255), 2)
    return out


cap = cv2.VideoCapture(VIDEO)
for t in T:
    cap.set(1, int(t * 30))
    ok, fr = cap.read()
    img = cv2.resize(fr[Y0:Y1, X0:X1], (W, H), interpolation=cv2.INTER_CUBIC)
    panels = [bev(img, tl) for tl in TILTS]
    gap = np.zeros((panels[0].shape[0], 6, 3), np.uint8)
    row = []
    for pnl in panels:
        row += [pnl, gap]
    cv2.imwrite(f'front_bev_t{int(t)}.jpg', np.hstack(row[:-1]))
    print('wrote', f'front_bev_t{int(t)}.jpg')
