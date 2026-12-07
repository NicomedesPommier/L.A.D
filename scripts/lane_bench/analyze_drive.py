# Diagnose a lane_drive run from bag2json.py output: drives, encoder vs command (speed_scale),
# lane observations, localizer corrections/rejections, obstacle distance, tracking.
# Usage: python scripts/lane_bench/analyze_drive.py drive.json
import json
import math
import sys

import numpy as np

D = json.load(open(sys.argv[1]))
CPS = (1 / (720 * 4)) * ((13 * 19) / (70 * 37)) * 2 * math.pi * (0.066 / 2)

print('== initial poses (Set Start)')
for t, x, y, yw in D['/initialpose']:
    print(f'  t {t:7.2f}  ({x:+.3f}, {y:+.3f})  yaw {math.degrees(yw):+6.1f}')
print('== planned paths')
for t, pts in D['/planned_path']:
    p = np.array(pts)
    L = np.sum(np.hypot(*np.diff(p, axis=0).T)) if len(p) > 1 else 0
    print(f'  t {t:7.2f}  {len(p)} pts, {L:.2f} m, from ({p[0][0]:+.2f},{p[0][1]:+.2f}) to ({p[-1][0]:+.2f},{p[-1][1]:+.2f})')

mc = np.array([[t] + v for t, n, v in D['/qcar2_motor_speed_cmd']])
moving = mc[:, 2] > 0.01
print('== driving intervals (motor throttle > 0)')
segs = []
start = None
for i in range(len(mc)):
    if moving[i] and start is None:
        start = mc[i, 0]
    if (not moving[i] or i == len(mc) - 1) and start is not None:
        if mc[i, 0] - start > 0.5:
            segs.append((start, mc[i, 0]))
        start = None
for a, b in segs:
    sel = (mc[:, 0] >= a) & (mc[:, 0] <= b)
    print(f'  {a:7.2f} -> {b:7.2f} s ({b - a:5.1f} s)  throttle {mc[sel, 2].mean():.2f}  steer mean {mc[sel, 1].mean():+.3f} '
          f'min {mc[sel, 1].min():+.3f} max {mc[sel, 1].max():+.3f}')

j = np.array(D['/qcar2_joint'])
enc_v = j[:, 1] * CPS
print('== encoder vs command while driving')
for a, b in segs:
    selc = (mc[:, 0] >= a + 1) & (mc[:, 0] <= b)
    sele = (j[:, 0] >= a + 1) & (j[:, 0] <= b)
    if sele.sum() > 3 and selc.sum() > 3:
        dist = np.sum(np.abs(enc_v[sele]) * 0.05)
        print(f'  {a:7.2f}: command {mc[selc, 2].mean():.3f} m/s, encoder {np.mean(np.abs(enc_v[sele])):.3f} m/s '
              f'(ratio {np.mean(np.abs(enc_v[sele])) / mc[selc, 2].mean():.3f}), encoder distance {dist:.2f} m')

lo = D['/lane_obs']
print('== lane observations')
ts = np.array([t for t, _ in lo])
print(f'  {len(lo)} in {ts[-1] - ts[0]:.0f} s = {len(lo) / (ts[-1] - ts[0]):.1f} Hz (median gap {np.median(np.diff(ts)) * 1000:.0f} ms, max {np.max(np.diff(ts)):.1f} s)')
valid = np.array([o['valid'] for _, o in lo])
print(f'  valid {100 * valid.mean():.0f}%')
whys = {}
for _, o in lo:
    if not o['valid']:
        whys[o.get('why')] = whys.get(o.get('why'), 0) + 1
print('  not valid because:', whys)
for a, b in segs:
    sel = [(t, o) for t, o in lo if a <= t <= b]
    v = [o for t, o in sel if o['valid']]
    if sel:
        offs = [o['offset'] for o in v]
        print(f'  drive {a:6.1f}: {len(sel)} obs, valid {100 * len(v) / len(sel):.0f}%, offset median '
              f'{np.median(offs) * 100 if offs else float("nan"):+.1f} cm range [{min(offs) * 100 if offs else 0:+.1f}, {max(offs) * 100 if offs else 0:+.1f}] cm, '
              f'quality median {np.median([o["quality"] for o in v]) if v else 0:.2f}, both-sides bands median {np.median([o["both"] for o in v]) if v else 0:.0f}')

print('== localizer status (last per drive)')
st = D['/lane_localizer/status']
for a, b in segs:
    sel = [s for t, s in st if a <= t <= b + 1]
    if sel:
        s0, s1 = sel[0], sel[-1]
        print(f'  drive {a:6.1f}: applied {s1["applied"] - s0["applied"]}, rejected {s1["rejected"] - s0["rejected"]}, '
              f'skipped {s1["skipped"] - s0["skipped"]}, lost {s1.get("lost")}, last why: {s1["why"]}, last innovation {s1.get("last")}, '
              f'correction {s1["correction"]}')
lost = [(t, v) for t, v in D['/lane_localizer/lost'] if v]
print('  lost=True first at', lost[0][0] if lost else None)

print('== obstacle distance minimum per drive')
od = np.array(D['/obstacle/distance'])
for a, b in segs:
    sel = (od[:, 0] >= a) & (od[:, 0] <= b + 2)
    if sel.any():
        i = np.argmin(od[sel, 1])
        print(f'  drive {a:6.1f}: min {od[sel, 1][i]:.2f} m at t {od[sel, 0][i]:.1f}')

print('== tracking per drive (start / end)')
tr = D['/tracking']
for a, b in segs:
    sel = [(t, d) for t, d in tr if a <= t <= b + 1]
    if sel:
        for t, d in (sel[0], sel[len(sel) // 2], sel[-1]):
            print(f'  t {t:6.1f}: s {d["s"]:.2f}/{d["length"]:.2f} remaining {d["remaining"]:.2f} cte {d["cte"] * 100:+.1f} cm '
                  f'heading_err {math.degrees(d["heading_error"]):+.1f} deg pos ({d["x"]:+.2f},{d["y"]:+.2f}) v {d["v"]:.2f} goal {d["goal_reached"]}')
