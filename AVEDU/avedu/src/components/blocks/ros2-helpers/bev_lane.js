// =============================================================================
// bev_lane.js
// Generator for the `bevLane` RosFlow node ("BEV Lane Detection").
//
// Lane detection on the Surround BEV (360°) image: because that image is metric
// and the car sits at a known pixel, it measures where the car is IN ITS LANE in
// metres and radians — not just "steer left/right" like the single-camera Lane
// Detection block — so it can correct the odometry against the map:
//
//   /bev/image + /bev/info + /bev/valid ─▶ BEV Lane Detection ─▶ /lane_obs (std_msgs/String JSON, every frame)
//                                                             ─▶ /bev_lane/image (annotated, only while watched)
//
// /lane_obs contract (car frame, metres / radians):
//   valid        a lane was seen well enough to use
//   offset       car centre − lane centre, sideways   (+ = car is LEFT of the centre)
//   heading      car heading − lane heading           (+ = car points LEFT of the lane)
//   curvature    lane curvature at the car (1/m, + = lane turns left)
//   quality      0..1 (share of bands that found the lane, both edges count more)
//   lane_width   measured edge-to-edge width (m), or null
//   why          why the frame was rejected (when valid is false)
// Same sign convention as the Route Tracker's cte / heading_error, so the Lane
// Localizer can compare them directly.
//
// How — two kinds of lane edge, each only where the cameras really see the ground:
//   painted lines  a white top-hat keeps bright strokes NARROWER than line_max_w
//                  (wide white floor, kerbs and big glare patches drop out), plus
//                  yellow paint by colour.
//   road edges     (`kerbs`) where a LARGE bright area (white floor, beige kerb,
//                  ≥ kerb_min_area) meets dark road (V < dark_max) — the road ends there.
// The area no camera sees (around the car, beyond max_range) comes from /bev/valid:
// it is black in /bev/image but is not road, and nothing next to it counts.
// The BEV is cut into bands across the car (behind, beside, ahead); in each band the
// left/right edges are searched for near last frame's lane (± search), paired when
// their spacing matches lane_width (± width_tol), and the band centres are fitted with
// y = a + b·x + c·x² (car frame): offset = −a, heading = −atan(b), curvature ≈ 2c.
// A fit whose offset jumps more than max_jump from the last frame is rejected.
// =============================================================================

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";
import { SDCS_LANE_WIDTH } from "../../../config/sdcsMat";

export const BEV_LANE_COLOURS = ["white+yellow", "white", "yellow"];

export function generateBevLaneCode(d) {
  if (!d) return "";
  const {
    nodeName    = "bev_lane",
    bevTopic    = "/bev/image",
    infoTopic   = "/bev/info",
    validTopic  = "/bev/valid",
    obsTopic    = "/lane_obs",
    imageTopic  = "/bev_lane/image",
    colours     = "white+yellow",
    laneWidth   = SDCS_LANE_WIDTH,
    tophatMin   = 35,      // a painted line is at least this much brighter than its surroundings
    lineMaxW    = 0.06,    // m: painted lines are narrower than this
    brightMin   = 140,     // floor / kerb: V at least this…
    satMax      = 70,      // …and S at most this
    darkMax     = 110,     // road: V below this
    kerbMinArea = 0.02,    // m²: smaller bright patches (glare) aren't the road's edge
    yellowHMin  = 15,      // OpenCV hue 0..179
    yellowHMax  = 45,
    yellowSMin  = 35,      // LAD's mat after white balance: yellow line H 25-42, S 40-73
    yellowVMin  = 90,
    xMin        = -0.6,
    xMax        = 0.8,
    band        = 0.05,
    search      = 0.07,
    widthTol    = 0.05,
    maxJump     = 0.06,
    minBands    = 5,
    kerbs       = true,
    canvasId,
  } = d;
  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const t = (x) => enforceWorkspace(x, ctx);
  const col = BEV_LANE_COLOURS.includes(colours) ? colours : "white+yellow";
  const className = pascalCase(nodeName);
  const yes = (v) => !(v === false || v === "false");

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# BEV Lane Detection — where the car is in its lane, from the 360° bird's-eye view
#   in : ${t(bevTopic)} (Image) · ${t(infoTopic)} (JSON) · ${t(validTopic)} (mask) from Surround BEV
#   out: ${t(obsTopic)} (JSON: valid, offset m, heading rad, curvature, quality, why)
#        ${t(imageTopic)} (annotated, only while someone watches it)
# offset  + = car LEFT of the lane centre · heading + = car points LEFT of the lane
# (the Route Tracker's cte / heading_error convention).
# Lane edges: thin painted lines (top-hat) and, with kerbs, where a large bright
# area meets dark road. Pixels no camera sees never count.
# =============================================================================

import json
import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
${LIVE_PARAMS_IMPORT_PY}
from sensor_msgs.msg import Image
from std_msgs.msg import String

LOST_FRAMES = 5    # frames without a lane before the search widens again
EDGE_PX = 3        # a road edge needs road and bright area within this many pixels of it


${LIVE_PARAMS_HELPER_PY}


def image_to_array(msg):
    ch = {'bgr8': 3, 'rgb8': 3, 'mono8': 1}.get(msg.encoding)
    if ch is None:
        raise ValueError(f'unsupported encoding {msg.encoding}')
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    if ch == 1:
        return a.reshape(msg.height, msg.width)
    a = a.reshape(msg.height, msg.width, ch)
    return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else a


def bgr_to_image(img, header):
    msg = Image()
    msg.header = header
    msg.height, msg.width = img.shape[:2]
    msg.encoding, msg.step = 'bgr8', img.shape[1] * 3
    msg.data = np.ascontiguousarray(img, dtype=np.uint8).tobytes()
    return msg


def runs(cols):
    """Consecutive column indices -> list of (first, last) runs."""
    if cols.size == 0:
        return []
    breaks = np.where(np.diff(cols) > 1)[0]
    starts = np.concatenate(([0], breaks + 1))
    ends = np.concatenate((breaks, [cols.size - 1]))
    return [(int(cols[s]), int(cols[e])) for s, e in zip(starts, ends)]


def odd(n):
    n = max(3, int(round(n)))
    return n if n % 2 else n + 1


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('bev_topic',     '${t(bevTopic)}')
        self.declare_parameter('info_topic',    '${t(infoTopic)}')
        self.declare_parameter('valid_topic',   '${t(validTopic)}')
        self.declare_parameter('obs_topic',     '${t(obsTopic)}')
        self.declare_parameter('image_topic',   '${t(imageTopic)}')
        self.declare_parameter('colours',       '${col}')         # lane paint: white+yellow | white | yellow
        self.declare_parameter('lane_width',    ${pyFloat(laneWidth, 0.266)})     # m, edge to edge
        self.declare_parameter('tophat_min',    ${pyFloat(tophatMin, 35)})      # painted line: this much brighter than around it
        self.declare_parameter('line_max_w',    ${pyFloat(lineMaxW, 0.06)})      # m: painted lines are narrower than this
        self.declare_parameter('bright_min',    ${pyFloat(brightMin, 140)})     # floor / kerb: V at least this…
        self.declare_parameter('sat_max',       ${pyFloat(satMax, 70)})      # …and S at most this
        self.declare_parameter('dark_max',      ${pyFloat(darkMax, 110)})     # road: V below this
        self.declare_parameter('kerb_min_area', ${pyFloat(kerbMinArea, 0.02)})      # m²: smaller bright patches are glare
        self.declare_parameter('yellow_h_min',  ${pyFloat(yellowHMin, 15)})      # yellow paint: hue (OpenCV 0..179) from…
        self.declare_parameter('yellow_h_max',  ${pyFloat(yellowHMax, 45)})      # …to
        self.declare_parameter('yellow_s_min',  ${pyFloat(yellowSMin, 35)})      # yellow paint: S at least this
        self.declare_parameter('yellow_v_min',  ${pyFloat(yellowVMin, 90)})      # yellow paint: V at least this
        self.declare_parameter('x_min',         ${pyFloat(xMin, -0.6)})     # m: fit the lane from here (behind the car)…
        self.declare_parameter('x_max',         ${pyFloat(xMax, 0.8)})      # …to here (ahead of it)
        self.declare_parameter('band',          ${pyFloat(band, 0.05)})     # m per band
        self.declare_parameter('search',        ${pyFloat(search, 0.07)})     # m: an edge may move this much per frame
        self.declare_parameter('width_tol',     ${pyFloat(widthTol, 0.05)})     # m: a left/right pair must be lane_width apart ± this
        self.declare_parameter('max_jump',      ${pyFloat(maxJump, 0.06)})     # m: reject a fit whose offset jumps more
        self.declare_parameter('min_bands',     ${parseInt(minBands, 10) || 5})          # bands needed for a valid fit
        self.declare_parameter('kerbs',         ${yes(kerbs) ? "True" : "False"})      # large bright area + dark road = the road's edge

        gp = lambda n: self.get_parameter(n).value
        self.colours = str(gp('colours'))
        self.lane_w = float(gp('lane_width'))
        self.tophat_min, self.line_max_w = float(gp('tophat_min')), float(gp('line_max_w'))
        self.bright_min, self.sat_max, self.dark_max = float(gp('bright_min')), float(gp('sat_max')), float(gp('dark_max'))
        self.kerb_min_area = float(gp('kerb_min_area'))
        self.y_h_min, self.y_h_max = float(gp('yellow_h_min')), float(gp('yellow_h_max'))
        self.y_s_min, self.y_v_min = float(gp('yellow_s_min')), float(gp('yellow_v_min'))
        self.x_min, self.x_max, self.band = float(gp('x_min')), float(gp('x_max')), float(gp('band'))
        self.search, self.width_tol, self.max_jump = float(gp('search')), float(gp('width_tol')), float(gp('max_jump'))
        self.min_bands = int(gp('min_bands'))
        self.kerbs = bool(gp('kerbs'))
        self._info = None
        self._valid = None          # bool mask: some camera sees this BEV pixel
        self._prior = None          # (a, b): lane centre y = a + b·x last frame
        self._lost = LOST_FRAMES
        self._n = self._nvalid = 0
        self._why = {}

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, gp('info_topic'), self._on_info, latched)
        self.create_subscription(Image, gp('valid_topic'), self._on_valid, latched)
        self.create_subscription(Image, gp('bev_topic'), self._on_bev, 2)
        self._obs_pub = self.create_publisher(String, gp('obs_topic'), 10)
        self._img_pub = self.create_publisher(Image, gp('image_topic'), 2)
        self.create_timer(5.0, self._report)

${liveParamsInitPy({
    colours:       ["'colours'", "live_choice('white+yellow', 'white', 'yellow')"],
    lane_width:    ["'lane_w'", "lambda v: max(0.05, float(v))"],
    tophat_min:    ["'tophat_min'", "float"],
    line_max_w:    ["'line_max_w'", "lambda v: max(0.01, float(v))"],
    bright_min:    ["'bright_min'", "float"],
    sat_max:       ["'sat_max'", "float"],
    dark_max:      ["'dark_max'", "float"],
    kerb_min_area: ["'kerb_min_area'", "float"],
    yellow_h_min:  ["'y_h_min'", "float"],
    yellow_h_max:  ["'y_h_max'", "float"],
    yellow_s_min:  ["'y_s_min'", "float"],
    yellow_v_min:  ["'y_v_min'", "float"],
    x_min:         ["'x_min'", "float"],
    x_max:         ["'x_max'", "float"],
    band:          ["'band'", "lambda v: max(0.01, float(v))"],
    search:        ["'search'", "float"],
    width_tol:     ["'width_tol'", "float"],
    max_jump:      ["'max_jump'", "float"],
    min_bands:     ["'min_bands'", "lambda v: max(2, int(v))"],
    kerbs:         ["'kerbs'", "lambda v: str(v).lower() in ('true', '1', 'yes')"],
  })}
        self.get_logger().info(f'BEV Lane Detection: {gp("bev_topic")} -> {gp("obs_topic")} (lane {self.lane_w:.3f} m)')

    def _on_info(self, msg):
        self._info = json.loads(msg.data)

    def _on_valid(self, msg):
        self._valid = image_to_array(msg) > 0

    # ── what is paint, what is road ──────────────────────────────────────────
    def masks(self, bev, ppm):
        """(lines, bright_area, road, seen): painted lines, large bright areas, dark road, pixels a camera sees."""
        h, w = bev.shape[:2]
        if self._valid is not None and self._valid.shape == (h, w):
            seen = self._valid
        else:                         # older Surround BEV without /bev/valid: unseen pixels are pure black
            seen = cv2.morphologyEx((bev.max(axis=2) > 0).astype(np.uint8), cv2.MORPH_CLOSE,
                                    np.ones((5, 5), np.uint8)) > 0
        # Stay a few pixels inside what the cameras see: edges of the blind area aren't lane edges.
        inner = cv2.erode(seen.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)
        hh, ss, vv = hsv[..., 0], hsv[..., 1], hsv[..., 2]
        lines = np.zeros((h, w), bool)
        if 'white' in self.colours:
            # Unseen pixels become bright, so anything touching the blind area is "wide", not a line.
            gray = np.where(seen, cv2.cvtColor(bev, cv2.COLOR_BGR2GRAY), 255).astype(np.uint8)
            k = odd(2.0 * self.line_max_w * ppm)
            tophat = cv2.morphologyEx(gray, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
            lines |= tophat >= self.tophat_min
        if 'yellow' in self.colours:
            lines |= (hh >= self.y_h_min) & (hh <= self.y_h_max) & (ss >= self.y_s_min) & (vv >= self.y_v_min)
        lines = (cv2.medianBlur(lines.astype(np.uint8) * 255, 3) > 0) & inner
        bright = ((vv >= self.bright_min) & (ss <= self.sat_max) & seen).astype(np.uint8)
        n, lab, stats, _ = cv2.connectedComponentsWithStats(bright, connectivity=4)
        big = np.zeros(n, bool)
        big[1:] = stats[1:, cv2.CC_STAT_AREA] >= self.kerb_min_area * ppm * ppm
        bright_area = big[lab]
        road = (vv < self.dark_max) & inner
        return lines, bright_area, road, seen

    def _on_bev(self, msg):
        if self._info is None:
            return
        info = self._info
        ppm, fwd, side = info['px_per_m'], info['forward'], info['side']
        try:
            bev = image_to_array(msg)
        except ValueError as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            return
        lines, bright_area, road, seen = self.masks(bev, ppm)
        h, w = lines.shape
        half = self.lane_w / 2.0
        # Wide search (lane lost): expect the car near the lane centre, accept anything within half a lane.
        wide = self._prior is None or self._lost >= LOST_FRAMES
        a0, b0 = (0.0, 0.0) if wide else self._prior
        tol = half if wide else self.search
        pts, marks = [], []          # band centres (x, y, weight, width); edges found (x, y, kind)
        nboth = 0
        y_of = lambda col: side - (col + 0.5) / ppm
        x = self.x_min
        while x + self.band <= self.x_max + 1e-9:
            r0 = int(max(0, (fwd - (x + self.band)) * ppm))
            r1 = int(min(h, (fwd - x) * ppm))
            x_mid = x + self.band / 2.0
            x += self.band
            if r1 - r0 < 1:
                continue
            c = a0 + b0 * x_mid                      # expected lane centre in this band
            lefts, rights = [], []                   # candidate edges (metres, + = left)
            for c0, c1 in runs(np.where(lines[r0:r1].any(axis=0))[0]):
                if (c1 - c0 + 1) / ppm <= self.line_max_w:
                    y = (y_of(c0) + y_of(c1)) / 2.0
                    lefts.append((y, 'line'))
                    rights.append((y, 'line'))
            if self.kerbs:
                b_prof = bright_area[r0:r1].mean(axis=0) > 0.5
                r_prof = road[r0:r1].mean(axis=0) > 0.5
                # Column j bright and road just right of it (toward smaller y): a road edge on the car's LEFT;
                # road just left of it and bright at j: a road edge on the car's RIGHT.
                for j in np.where(b_prof[:-1] & ~b_prof[1:])[0]:
                    if r_prof[j + 1:j + 1 + EDGE_PX].any():
                        lefts.append((y_of(j + 0.5), 'edge'))
                for j in np.where(~b_prof[:-1] & b_prof[1:])[0]:
                    if r_prof[max(0, j - EDGE_PX + 1):j + 1].any():
                        rights.append((y_of(j + 0.5), 'edge'))
            yl = self.pick([e for e in lefts if e[0] > c], c + half, tol)
            yr = self.pick([e for e in rights if e[0] < c], c - half, tol)
            if yl and yr and abs((yl[0] - yr[0]) - self.lane_w) < self.width_tol:
                pts.append((x_mid, (yl[0] + yr[0]) / 2.0, 2.0, yl[0] - yr[0]))
                nboth += 1
            elif yl and not yr:
                pts.append((x_mid, yl[0] - half, 1.0, None))
            elif yr and not yl:
                pts.append((x_mid, yr[0] + half, 1.0, None))
            for e in (yl, yr):                       # (a pair with the wrong spacing is dropped)
                if e:
                    marks.append((x_mid, e[0], e[1]))
        obs = self.fit(pts, nboth, wide)
        self._n += 1
        self._nvalid += int(obs['valid'])
        if not obs['valid']:
            self._why[obs['why']] = self._why.get(obs['why'], 0) + 1
        self._obs_pub.publish(String(data=json.dumps(obs)))
        if self._img_pub.get_subscription_count() > 0:
            self._img_pub.publish(bgr_to_image(self.draw(bev, lines, bright_area, seen, marks, obs, info), msg.header))

    @staticmethod
    def pick(cands, expect, tol):
        """The candidate closest to where the edge is expected, within tol (lines win ties)."""
        best = None
        for y, kind in cands:
            d = abs(y - expect) + (0.0 if kind == 'line' else 0.005)
            if d < tol and (best is None or d < best[2]):
                best = (y, kind, d)
        return best

    def fit(self, pts, nboth, wide):
        nbands = max(1, int(round((self.x_max - self.x_min) / self.band)))
        obs = {'stamp': time.time(), 'valid': False, 'offset': None, 'heading': None,
               'curvature': None, 'quality': 0.0, 'bands': len(pts), 'both': nboth, 'lane_width': None,
               'why': 'too few bands with a lane edge'}
        if len(pts) >= self.min_bands:
            P = np.array([(p[0], p[1], p[2]) for p in pts])
            xs, ys, ws = P[:, 0], P[:, 1], P[:, 2]
            span = xs.max() - xs.min()
            obs['why'] = 'lane seen over too short a stretch'
            if span >= 0.25:
                deg = 2 if span >= 0.6 and len(pts) >= 6 else 1
                coef = np.polyfit(xs, ys, deg, w=ws)
                keep = np.abs(np.polyval(coef, xs) - ys) < 0.03      # drop outliers, refit
                obs['why'] = 'edges do not line up'
                if keep.sum() >= self.min_bands:
                    coef = np.polyfit(xs[keep], ys[keep], deg, w=ws[keep])
                    if deg == 1:
                        coef = np.concatenate(([0.0], coef))
                    c2, b, a = (float(v) for v in coef)
                    if not wide and self._prior is not None and abs(a - self._prior[0]) > self.max_jump:
                        obs['why'] = f'jump of {abs(a - self._prior[0]) * 100:.0f} cm from the last frame'
                    else:
                        widths = [p[3] for p in pts if p[3] is not None]
                        obs.update(valid=True, why=None, offset=-a, heading=-math.atan(b), curvature=2.0 * c2,
                                   quality=round(min(1.0, (int(keep.sum()) + nboth) / (1.5 * nbands)), 3),
                                   lane_width=float(np.mean(widths)) if widths else None)
                        self._prior = (a, b)
                        self._lost = 0
                        return obs
        self._lost += 1
        return obs

    def draw(self, bev, lines, bright_area, seen, marks, obs, info):
        ppm, fwd, side = info['px_per_m'], info['forward'], info['side']
        to_px = lambda x, y: (int(round((side - y) * ppm)), int(round((fwd - x) * ppm)))
        out = bev.copy()
        out[bright_area] = (0.6 * out[bright_area] + (60, 40, 0)).astype(np.uint8)    # floor / kerbs: blue tint
        out[lines] = (0.4 * out[lines] + (0, 150, 0)).astype(np.uint8)                 # painted lines: green
        out[~seen] = (40, 0, 40)                                                       # no camera sees it
        x0, x1, y0, y1 = info.get('footprint', (-0.2, 0.2, -0.1, 0.1))
        cv2.rectangle(out, to_px(x1, y0), to_px(x0, y1), (200, 120, 40), 1)
        cv2.arrowedLine(out, to_px(0, 0), to_px(0.25, 0), (200, 120, 40), 1, tipLength=0.3)
        for x, y, kind in marks:
            cv2.circle(out, to_px(x, y), 2, (0, 0, 255) if kind == 'line' else (255, 120, 0), -1)
        if obs['valid'] and self._prior is not None:
            a, b = self._prior
            for k in range(len(np.arange(self.x_min, self.x_max, 0.05)) - 1):
                xa = self.x_min + 0.05 * k
                cv2.line(out, to_px(xa, a + b * xa), to_px(xa + 0.05, a + b * (xa + 0.05)), (0, 229, 255), 1)
            label = f'{obs["offset"] * 100:+.1f} cm  {math.degrees(obs["heading"]):+.1f} deg  q {obs["quality"]:.2f}'
        else:
            label = f'lane: none ({obs["why"]})'
        cv2.putText(out, label, (4, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (0, 229, 255), 1, cv2.LINE_AA)
        return out

    def _report(self):
        if self._n:
            why = ', '.join(f'{k}: {v}' for k, v in sorted(self._why.items(), key=lambda kv: -kv[1]))
            self.get_logger().info(f'lane seen in {100.0 * self._nvalid / self._n:.0f}% of {self._n} BEV frames'
                                   + (f' (not seen: {why})' if why else ''))
        else:
            self.get_logger().warn('no BEV frames yet — is Surround BEV running?')
        self._n = self._nvalid = 0
        self._why = {}


def main(args=None):
    rclpy.init(args=args)
    node = ${className}()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
