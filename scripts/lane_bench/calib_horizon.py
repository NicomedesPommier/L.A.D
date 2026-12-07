# Camera calibration from a screen recording of LAD's Viz tab (2026-11-24: CSI front widget).
# X0..Y1 below = where the camera image sits in the recording (find it again for a new
# recording/layout). Results that day: equidistant f = 318.86 px fits (plumb-line),
# the front camera points 2.6 deg up -> Surround BEV pose_front tilt -2.6.
"""Estimate the CSI front camera's tilt from the screen recording.

Undistort each frame to a pinhole view (equidistant f = 318.86, the plumb-line result).
Ground lines that are parallel in the world (lane lines, road edges) meet at a vanishing
point on the horizon. For a level camera the horizon is the principal point's row; the
offset gives the tilt:  tilt_up = atan((v_horizon - cy_out) / fout).
Lines are found with Hough in the ground part of the image; every pair of a left-leaning
and a right-leaning long line votes for its intersection row.
"""
import math
import sys

import cv2
import numpy as np

VIDEO = sys.argv[1]
X0, X1, Y0, Y1 = 45, 583, 427, 696
W, H = 820, 410
CX, CY, F = 401.34, 201.5, 318.86
FY = F * 312.14 / 318.86
FOUT, OW, OH = 260.0, 1100, 560

u, v = np.meshgrid(np.arange(OW, dtype=np.float64), np.arange(OH, dtype=np.float64))
xn, yn = (u - OW / 2) / FOUT, (v - OH / 2) / FOUT
rn = np.sqrt(xn * xn + yn * yn)
th = np.arctan(rn)
s = np.where(rn > 1e-9, th / np.maximum(rn, 1e-9), 1.0)
MX, MY = (CX + F * s * xn).astype(np.float32), (CY + FY * s * yn).astype(np.float32)
VALID = cv2.remap(np.full((H, W), 255, np.uint8), MX, MY, cv2.INTER_NEAREST, borderValue=0)

cap = cv2.VideoCapture(VIDEO)
n = int(cap.get(7))
rows, used = [], 0
for fi in range(0, n, 10):                       # every third of a second
    cap.set(1, fi)
    ok, fr = cap.read()
    if not ok:
        continue
    img = cv2.resize(fr[Y0:Y1, X0:X1], (W, H), interpolation=cv2.INTER_CUBIC)
    und = cv2.remap(img, MX, MY, cv2.INTER_LINEAR)
    g = cv2.GaussianBlur(cv2.cvtColor(und, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    e = cv2.Canny(g, 50, 140)
    e[cv2.erode(VALID, np.ones((9, 9), np.uint8)) == 0] = 0
    e[:OH // 2 + 10] = 0                          # ground only (below the image centre)
    segs = cv2.HoughLinesP(e, 1, np.pi / 360, 50, minLineLength=90, maxLineGap=4)
    if segs is None:
        continue
    segs = np.asarray(segs).reshape(-1, 4).astype(float)
    lines = []
    for x1, y1, x2, y2 in segs:
        if x2 == x1:
            continue
        m = (y2 - y1) / (x2 - x1)
        if 0.12 < abs(m) < 3.0:                   # not horizontal (stop lines), not vertical
            lines.append((m, y1 - m * x1, math.hypot(x2 - x1, y2 - y1)))
    left = sorted([l for l in lines if l[0] < 0], key=lambda l: -l[2])[:3]
    right = sorted([l for l in lines if l[0] > 0], key=lambda l: -l[2])[:3]
    for ml, bl, ll in left:
        for mr, br, lr in right:
            x = (br - bl) / (ml - mr)
            y = ml * x + bl
            if 0 <= x < OW and OH * 0.3 < y < OH * 0.75:
                rows.append((y, min(ll, lr)))
    used += 1

rows = np.array(rows)
ys, ws = rows[:, 0], rows[:, 1]
hist, edges = np.histogram(ys, bins=np.arange(OH * 0.3, OH * 0.75, 4), weights=ws)
k = int(np.argmax(hist))
peak = 0.5 * (edges[k] + edges[k + 1])
near = np.abs(ys - peak) < 12
vh = float(np.average(ys[near], weights=ws[near]))
tilt_up = math.degrees(math.atan((vh - OH / 2) / FOUT))
print(f'frames with ground lines: {used}, vanishing-point votes: {len(ys)} ({near.sum()} near the peak)')
print(f'horizon row {vh:.1f} vs principal-point row {OH / 2:.0f} in the pinhole view (fout {FOUT:.0f})')
print(f'=> the front camera points {tilt_up:+.1f} deg UP from level (pose tilt = {-tilt_up:+.1f} deg, + = down)')
print('equivalently: principal point cy ~', round(CY + FY * math.radians(tilt_up), 1), 'instead of', CY)
top = sorted(zip(hist, edges[:-1]), reverse=True)[:5]
print('strongest horizon rows:', [(int(e), round(h)) for h, e in top])

# draw the estimated horizon and the level-camera horizon on a few undistorted frames
sheet = []
for t in (8, 62, 89, 104, 118):
    cap.set(1, int(t * 30))
    ok, fr = cap.read()
    und = cv2.remap(cv2.resize(fr[Y0:Y1, X0:X1], (W, H), interpolation=cv2.INTER_CUBIC), MX, MY, cv2.INTER_LINEAR)
    cv2.line(und, (0, OH // 2), (OW, OH // 2), (255, 200, 0), 1)           # level camera
    cv2.line(und, (0, int(vh)), (OW, int(vh)), (0, 0, 255), 2)             # measured
    cv2.putText(und, f't={t}s  blue: level camera  red: measured horizon', (10, 30), 0, 0.8, (0, 0, 255), 2)
    sheet.append(cv2.resize(und, (825, 420)))
cv2.imwrite('horizon_check.jpg', np.vstack(sheet[:3]))
cv2.imwrite('horizon_check2.jpg', np.vstack(sheet[3:]))
