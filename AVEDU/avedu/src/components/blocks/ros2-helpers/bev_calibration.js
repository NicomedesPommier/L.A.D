// =============================================================================
// bev_calibration.js
// Generator for the `bevCalibration` RosFlow node ("Camera & Lane Calibration").
//
// A keyboard tool (run it in the QCar terminal) that retunes the running
// Surround BEV and BEV Lane Detection nodes live, through their parameter
// services, while you watch the result in the Viz tab:
//
//   GEOMETRY page  → surround_bev: each camera's tilt and yaw, camera height,
//                    focal length, ground range. Put the car centred and straight
//                    in a straight lane and watch /bev/view: the dashed lane guides
//                    must lie on the lane edges, and lines must stay straight and
//                    continuous across the camera seams.
//   LANE page      → bev_lane: white / yellow paint thresholds, lane width, search.
//                    Watch /bev_lane/image (paint is green, the fit yellow) and the
//                    live /lane_obs readout here.
//
//   ↑/↓ pick a row · ←/→ change it · [ ] change ×5 · 0 undo the row
//   TAB switch page · s save a params file · q quit (prints what to put in the blocks)
//
// Nothing moves: it only sets parameters. The values live in the nodes until
// they restart — put them in the blocks (or launch with the saved params file).
// =============================================================================

import { pascalCase, enforceWorkspace } from "./utils";

export function generateBevCalibrationCode(d) {
  if (!d) return "";
  const {
    nodeName  = "bev_calibration",
    bevNode   = "surround_bev",
    laneNode  = "bev_lane",
    obsTopic  = "/lane_obs",
    canvasId,
  } = d;
  const qcar = Boolean(d?.isQCarMode);
  const ctx = { canvasId, isQCarMode: qcar };
  const t = (x) => enforceWorkspace(x, ctx);
  const className = pascalCase(nodeName);
  const savePath = qcar ? "/home/nvidia/lad_ws/lane_drive_calibration.yaml" : "~/lane_drive_calibration.yaml";

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Camera & Lane Calibration — live keyboard tuning of /${bevNode} and /${laneNode}
#   GEOMETRY: camera tilt / yaw, height, focal length, range  (watch /bev/view)
#   LANE    : paint thresholds, lane width, search            (watch /bev_lane/image)
#   up/down row · left/right change · [ ] x5 · 0 undo row · TAB page · s save · q quit
# Run it in the QCar terminal while Surround BEV and BEV Lane Detection run.
# =============================================================================

import curses
import json
import math
import os
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.srv import GetParameters, SetParameters
from std_msgs.msg import String

BEV, LANE = '${bevNode}', '${laneNode}'
CAMS = ('front', 'right', 'back', 'left')
SAVE_PATH = os.path.expanduser('${savePath}')

# (label, node, parameter, how it is stored, step, extra)
#   num        plain number parameter
#   int        integer parameter
#   pose:i     the i-th number of a 'x, y, yaw[, tilt]' pose string (3 = tilt, 2 = yaw)
#   focal      fx and fy of the 'fx, fy, cx, cy' intrinsics, scaled together (step in %)
GEOMETRY = [('All cameras tilt (deg down)', BEV, 'pitch_deg', 'num', 0.5)]
for _c in CAMS:
    GEOMETRY += [(f'{_c:5s} tilt (deg down)', BEV, 'pose_' + _c, 'pose:3', 0.5),
                 (f'{_c:5s} yaw (deg)', BEV, 'pose_' + _c, 'pose:2', 0.5)]
GEOMETRY += [('Camera height (m)', BEV, 'cam_height', 'num', 0.002),
             ('Focal length (%)', BEV, 'intrinsics', 'focal', 1.0),
             ('Ground range (m)', BEV, 'max_range', 'num', 0.05),
             ('Lane guides width (m)', BEV, 'ref_lane_width', 'num', 0.002)]
LANE_ROWS = [('Line: brighter by', LANE, 'tophat_min', 'num', 5.0),
             ('Line: max width (m)', LANE, 'line_max_w', 'num', 0.005),
             ('Floor/kerb: min brightness', LANE, 'bright_min', 'num', 5.0),
             ('Floor/kerb: max saturation', LANE, 'sat_max', 'num', 5.0),
             ('Road: max brightness', LANE, 'dark_max', 'num', 5.0),
             ('Yellow: hue from', LANE, 'yellow_h_min', 'num', 1.0),
             ('Yellow: hue to', LANE, 'yellow_h_max', 'num', 1.0),
             ('Yellow: min saturation', LANE, 'yellow_s_min', 'num', 5.0),
             ('Yellow: min brightness', LANE, 'yellow_v_min', 'num', 5.0),
             ('Lane width (m)', LANE, 'lane_width', 'num', 0.002),
             ('Marking search +- (m)', LANE, 'search', 'num', 0.005),
             ('Lane width tolerance (m)', LANE, 'width_tol', 'num', 0.005),
             ('Bands needed', LANE, 'min_bands', 'int', 1)]
PAGES = (('GEOMETRY  (watch /bev/view)', GEOMETRY), ('LANE  (watch /bev_lane/image)', LANE_ROWS))


def nums(s):
    return [float(x) for x in str(s).replace(';', ',').split(',') if x.strip()]


def fmt(vals):
    return ', '.join(f'{v:.4g}' for v in vals)


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')
        self.values = {}        # (node, param) -> current value (number or string)
        self.start = {}         # (node, param) -> value when the tool started
        self.focal0 = None      # intrinsics at start (focal % is relative to it)
        self.focal_pct = 100.0
        self.obs = None
        self.msg = ''
        self._param_clients = {n: (self.create_client(GetParameters, f'/{n}/get_parameters'),
                            self.create_client(SetParameters, f'/{n}/set_parameters')) for n in (BEV, LANE)}
        self.create_subscription(String, '${t(obsTopic)}', self._on_obs, 10)

    def _on_obs(self, msg):
        try:
            self.obs = json.loads(msg.data)
        except ValueError:
            pass

    # ── parameter services ───────────────────────────────────────────────────
    def _wait(self, future, timeout=3.0):
        end = time.time() + timeout
        while not future.done() and time.time() < end:
            time.sleep(0.01)
        return future.result() if future.done() else None

    def load(self):
        for node in (BEV, LANE):
            names = sorted({p for _, n, p, _, _ in GEOMETRY + LANE_ROWS if n == node})
            get = self._param_clients[node][0]
            if not get.wait_for_service(timeout_sec=3.0):
                self.msg += f'/{node} is not running. '
                continue
            res = self._wait(get.call_async(GetParameters.Request(names=names)))
            if res is None:
                self.msg += f'/{node} did not answer. '
                continue
            for name, pv in zip(names, res.values):
                if pv.type == 0:                          # PARAMETER_NOT_SET: an older node without it
                    continue
                self.values[(node, name)] = Parameter.from_parameter_msg(ParameterMsg(name=name, value=pv)).value
        self.start = dict(self.values)
        if (BEV, 'intrinsics') in self.values:
            self.focal0 = nums(self.values[(BEV, 'intrinsics')])

    def set(self, node, name, value):
        p = Parameter(name, value=value)
        res = self._wait(self._param_clients[node][1].call_async(SetParameters.Request(parameters=[p.to_parameter_msg()])))
        if res is None:
            self.msg = f'/{node} did not answer'
            return False
        r = res.results[0]
        if not r.successful:
            self.msg = f'{name}: {r.reason}'
            return False
        self.values[(node, name)] = value
        self.msg = f'{name} = {value}'
        return True

    # ── one row ──────────────────────────────────────────────────────────────
    def shown(self, row):
        _, node, name, kind, _ = row
        v = self.values.get((node, name))
        if v is None:
            return '(not running)'
        if kind.startswith('pose:'):
            vals = nums(v) + [0.0]
            return f'{vals[int(kind[5:])]:+.1f}'
        if kind == 'focal':
            return f'{self.focal_pct:.0f} %   (fx {nums(v)[0]:.1f})'
        if kind == 'int':
            return str(int(v))
        return f'{float(v):.3f}'

    def change(self, row, steps):
        _, node, name, kind, step = row
        v = self.values.get((node, name))
        if v is None:
            return
        if kind.startswith('pose:'):
            i = int(kind[5:])
            vals = nums(v)
            vals += [0.0] * (i + 1 - len(vals))
            vals[i] = round(vals[i] + steps * step, 3)
            self.set(node, name, fmt(vals))
        elif kind == 'focal':
            pct = max(50.0, min(200.0, self.focal_pct + steps * step))
            f = self.focal0[:]
            f[0], f[1] = f[0] * pct / 100.0, f[1] * pct / 100.0
            if self.set(node, name, fmt(f)):
                self.focal_pct = pct
        elif kind == 'int':
            self.set(node, name, max(1, int(v) + int(steps)))
        else:
            self.set(node, name, round(float(v) + steps * step, 4))

    def undo(self, row):
        _, node, name, kind, _ = row
        if (node, name) in self.start:
            if self.set(node, name, self.start[(node, name)]) and kind == 'focal':
                self.focal_pct = 100.0

    # ── output ───────────────────────────────────────────────────────────────
    def changed(self):
        return {k: v for k, v in self.values.items() if self.start.get(k) != v}

    def save(self):
        lines = []
        for node in (BEV, LANE):
            mine = {p: v for (n, p), v in self.values.items() if n == node}
            if not mine:
                continue
            lines += [f'{node}:', '  ros__parameters:']
            for p, v in sorted(mine.items()):
                lines.append(f"    {p}: {repr(v) if isinstance(v, str) else v}")
        try:
            with open(SAVE_PATH, 'w') as f:
                f.write(chr(10).join(lines) + chr(10))
            self.msg = f'saved {SAVE_PATH}'
        except OSError as e:
            self.msg = f'cannot save: {e}'

    def run(self, scr):
        curses.curs_set(0)
        scr.nodelay(True)
        scr.keypad(True)
        page, sel = 0, 0
        while rclpy.ok():
            rows = PAGES[page][1]
            k = scr.getch()
            if k == ord('q'):
                break
            elif k == 9:                                   # TAB
                page, sel = 1 - page, 0
                continue
            elif k == curses.KEY_UP:
                sel = (sel - 1) % len(rows)
            elif k == curses.KEY_DOWN:
                sel = (sel + 1) % len(rows)
            elif k in (curses.KEY_LEFT, curses.KEY_RIGHT, ord('['), ord(']')):
                sign = -1 if k in (curses.KEY_LEFT, ord('[')) else 1
                self.change(rows[sel], sign * (5 if k in (ord('['), ord(']')) else 1))
            elif k == ord('0'):
                self.undo(rows[sel])
            elif k == ord('s'):
                self.save()
            scr.erase()
            h, w = scr.getmaxyx()
            put = lambda y, x, s, a=0: scr.addstr(y, x, s[:max(0, w - x - 1)], a) if y < h - 1 else None
            put(0, 0, 'QCar Camera & Lane Calibration', curses.A_BOLD)
            put(1, 0, f'[{PAGES[page][0]}]   TAB: other page')
            for i, row in enumerate(rows):
                put(3 + i, 2, f'{row[0]:28s} {self.shown(row)}', curses.A_REVERSE if i == sel else 0)
            y = 4 + len(rows)
            o = self.obs or {}
            if o.get('valid'):
                put(y, 2, f'lane: offset {o["offset"] * 100:+.1f} cm  heading {math.degrees(o["heading"]):+.1f} deg  '
                          f'quality {o["quality"]:.2f}  width {o["lane_width"] or 0:.3f} m')
            else:
                put(y, 2, f'lane: not seen ({o.get("why") or "?"})' if self.obs else 'lane: no /lane_obs yet')
            put(y + 2, 2, 'up/down row   left/right change   [ ] x5   0 undo row   s save   q quit')
            put(y + 3, 2, 'Car centred and straight in a straight lane: dashed guides on the lane edges.')
            put(y + 5, 2, self.msg)
            scr.refresh()
            time.sleep(0.05)


def main(args=None):
    rclpy.init(args=args)
    node = ${className}()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()   # service replies + /lane_obs
    node.load()
    try:
        curses.wrapper(node.run)
    except KeyboardInterrupt:
        pass
    finally:
        changed = node.changed()
        print()
        if not changed:
            print('Nothing changed.')
        else:
            print('Changed (live in the nodes until they restart) - put these in the blocks:')
            for (n, p), v in sorted(changed.items()):
                print(f'  {n:14s} {p:16s} {node.start.get((n, p))!s:>28} -> {v}')
            print(f'or save them with s and launch with --params-file {SAVE_PATH}')
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
