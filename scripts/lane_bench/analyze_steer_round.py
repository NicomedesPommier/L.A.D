"""Analyze one steer_round.py run: how much the car turned while 'driving straight'."""
import json, math, sys
import numpy as np
CPS = (1 / (720 * 4)) * ((13 * 19) / (70 * 37)) * 2 * math.pi * (0.066 / 2)
SCALE, L = 1.233, 0.26
for f in sys.argv[1:]:
    d = json.load(open(f))
    imu, jt, cm = np.array(d['imu']), np.array(d['joint']), np.array(d['cmds'])
    t_drive0 = cm[cm[:, 2] > 0][0, 0]; t_drive1 = cm[cm[:, 2] > 0][-1, 0]
    still = imu[imu[:, 0] < t_drive0 - 0.2]
    bias = float(np.median(still[:, 1])) if len(still) > 5 else 0.0
    # integrate heading and position over the drive and the coast after it
    win = (imu[:, 0] >= t_drive0) & (imu[:, 0] <= t_drive1 + 1.2)
    ti, wz = imu[win, 0], imu[win, 1] - bias
    v = np.interp(ti, jt[:, 0], jt[:, 1]) * CPS * SCALE
    dt = np.diff(ti, prepend=ti[0])
    yaw = np.cumsum(wz * dt)
    x = np.cumsum(v * np.cos(yaw) * dt); y = np.cumsum(v * np.sin(yaw) * dt)
    dist = float(np.sum(np.abs(v) * dt))
    cruise = (ti > t_drive0 + 0.6) & (ti < t_drive1) & (v > 0.05)
    w_c, v_c = float(np.mean(wz[cruise])), float(np.mean(v[cruise]))
    delta = math.atan(w_c * L / v_c) if v_c > 0 else float('nan')
    side = 'LEFT' if y[-1] > 0.005 else ('RIGHT' if y[-1] < -0.005 else 'straight')
    print(f'{f}: offset {d["offset"]:+.3f} rad | distance {dist:.2f} m | heading change {math.degrees(yaw[-1]):+.1f} deg | '
          f'sideways drift {y[-1] * 100:+.1f} cm ({side}) | turning like steering {math.degrees(delta):+.2f} deg '
          f'({delta:+.3f} rad) | gyro bias {bias:+.4f} rad/s')
