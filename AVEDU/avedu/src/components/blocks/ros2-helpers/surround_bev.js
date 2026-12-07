// =============================================================================
// surround_bev.js
// Generator for the `surroundBev` RosFlow node ("Surround BEV (360°)").
//
// Stitches the QCar 2's four CSI cameras into ONE top-down image of the ground
// around the car (bird's-eye view), in metres, with the car at a known pixel:
//
//   /camera/csi_front|right|back|left/compressed ─▶ Surround BEV ─▶ /bev/image (sensor_msgs/Image, bgr8)
//                                                                ─▶ /bev/info  (JSON, latched: scale + extent)
//                                                                ─▶ /bev/view  (for people: blended, grid, car, lane guides)
//                                                                ─▶ /bev/panorama (Quanser's 360 strip, front in the middle)
// /bev/image is what BEV Lane Detection reads: sharp, one camera per pixel, nothing
// drawn on it. /bev/view and /bev/panorama are only computed while someone watches.
//
// How: every BEV pixel is a point on the ground (x forward, y left, z = 0 in the
// car frame). It is projected into each camera with the camera model below, and
// taken from the camera that sees it closest to its optical axis (sharpest).
// Those lookups are computed ONCE into cv2.remap tables, so each frame costs
// four small remaps. The car's own footprint is blanked (no camera sees under it).
//
// Camera model (live — retune while watching /bev/image in the Viz tab):
//   fisheye  equidistant + Kannala-Brandt k1..k4 (OpenCV cv2.fisheye). The QCar 2
//            CSI lenses are ~160° fisheyes; with k = 0 this is the plain f·θ lens.
//   pinhole  radial-tangential k1 k2 p1 p2 k3 (OpenCV default; simulator cameras).
// Intrinsics default to Quanser's CSI calibration at 820×410 (fx 318.86, fy 312.14,
// cx 401.34, cy 201.50 — SDCS skills activity 02); they are scaled to the image
// size actually received. Mounting poses default to Quanser's QCar 2 URDF
// (all four cameras 0.093 m above the ground, level). Each pose may add a 4th
// number, that camera's own tilt (° down) on top of pitch_deg. Ground further than
// max_range from a camera is left out: the cameras are only ~9 cm high, so far
// ground covers a few pixel rows and comes out as long smears.
// White balance (live, white_balance = auto | fixed | off): the QCar 2's CSI cameras
// give everything a pink/magenta cast (LAD's car, 2026-11-24: the white floor came out
// B 160 G 148 R 175 and the yellow line at hue 10-18 instead of ~30, so colour
// thresholds missed it). 'auto' measures per camera, on the bright lower-image pixels
// (floor, lane paint — assumed neutral), the gains that make them grey, smooths them
// over time and applies them before the BEV; 'fixed' uses wb_gains (B, G, R).
// Straight lane lines must look straight in /bev/image: if they bend outward or
// inward, retune f / the distortion; if the four views don't meet, the poses/pitch.
// =============================================================================

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY,
} from "./utils";
import { SDCS_LANE_WIDTH } from "../../../config/sdcsMat";

export const BEV_CAMERA_MODELS = ["fisheye", "pinhole"];
export const WHITE_BALANCE_MODES = ["auto", "fixed", "off"];

const pyStr = (s) => `'${String(s).replace(/\\/g, "\\\\").replace(/'/g, "\\'")}'`;

export function generateSurroundBevCode(d) {
  if (!d) return "";
  const {
    nodeName     = "surround_bev",
    frontTopic   = "/camera/csi_front/compressed",
    rightTopic   = "/camera/csi_right/compressed",
    backTopic    = "/camera/csi_back/compressed",
    leftTopic    = "/camera/csi_left/compressed",
    outputTopic  = "/bev/image",
    infoTopic    = "/bev/info",
    validTopic   = "/bev/valid",
    viewTopic    = "/bev/view",
    panoramaTopic = "/bev/panorama",
    maxRange     = 0.9,      // m from each camera
    refLaneWidth = SDCS_LANE_WIDTH,   // /bev/view draws the lane edges of a centred car (0 = off)
    rateHz       = 10,
    pxPerM       = 150,
    forward      = 1.0,      // m of ground ahead of the car's centre
    back         = 0.8,      // m behind
    side         = 0.6,      // m to each side
    cameraModel  = "fisheye",
    intrinsics   = "318.86, 312.14, 401.34, 201.5",   // fx, fy, cx, cy at calib width
    calibWidth   = 820,
    distortion   = "0, 0, 0, 0",
    camHeight    = 0.093,
    pitchDeg     = 0,
    maxAngleDeg  = 78,
    decodeScale  = 2,
    whiteBalance = "auto",
    wbGains      = "1.0, 1.09, 0.92",   // B, G, R (fixed mode; LAD's car measured 1.005, 1.089, 0.92)
    poseFront    = "0.192, 0.0, 0",
    poseRight    = "0.129, -0.068, -90",
    poseBack     = "-0.167, 0.0, 180",
    poseLeft     = "0.128, 0.052, 90",
    footprint    = "-0.22, 0.23, -0.115, 0.115",
    canvasId,
  } = d;
  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const t = (x) => enforceWorkspace(x, ctx);
  const model = BEV_CAMERA_MODELS.includes(cameraModel) ? cameraModel : "fisheye";
  const className = pascalCase(nodeName);
  const ds = Math.max(1, Math.min(8, parseInt(decodeScale, 10) || 1));
  const wb = WHITE_BALANCE_MODES.includes(whiteBalance) ? whiteBalance : "auto";

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Surround BEV (360°) — the four CSI cameras stitched into one top-down view
#   in : ${t(frontTopic)} · ${t(rightTopic)} · ${t(backTopic)} · ${t(leftTopic)}
#   out: ${t(outputTopic)} (Image bgr8: up = car forward, left = car left)
#        ${t(infoTopic)} (JSON, latched: px_per_m, extent, the car's pixel)
#        ${t(validTopic)} (mono8, latched: 255 where some camera sees the ground)
#        ${t(viewTopic)} · ${t(panoramaTopic)} (for people, only while watched)
# A BEV pixel (col, row) is the ground point
#   x = forward - (row + 0.5) / px_per_m      (m ahead of the car's centre)
#   y = side    - (col + 0.5) / px_per_m      (m to its left)
# Camera model '${model}', camera height ${camHeight} m. Every geometry parameter is
# live: retune it while watching ${t(outputTopic)} (Viz tab → LANE DETECTION widget).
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
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

CAMS = ('front', 'right', 'back', 'left')
STALE_S = 1.0      # a camera silent this long is left out (black) instead of frozen
WB_EVERY = 10      # auto white balance: re-measure every N frames per camera…
WB_ALPHA = 0.2     # …and move this far toward the new gains


${LIVE_PARAMS_HELPER_PY}


def floats(n, m=None):
    """Converter: 'a, b, c' -> [a, b, c] with n (to m) numbers."""
    m = m or n
    def conv(v):
        vals = [float(x) for x in str(v).replace(';', ',').split(',') if x.strip()]
        if not n <= len(vals) <= m:
            raise ValueError(f'needs {n if n == m else f"{n} or {m}"} comma-separated numbers')
        return vals
    return conv


def image_to_bgr(msg):
    """sensor_msgs/Image -> BGR ndarray without cv_bridge (lad_qcar has none)."""
    ch = {'bgr8': 3, 'rgb8': 3, 'mono8': 1, 'bgra8': 4, 'rgba8': 4}.get(msg.encoding)
    if ch is None:
        raise ValueError(f'unsupported encoding {msg.encoding}')
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch)
    if msg.encoding == 'rgb8':
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    if msg.encoding == 'mono8':
        return cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
    if msg.encoding == 'bgra8':
        return cv2.cvtColor(a, cv2.COLOR_BGRA2BGR)
    if msg.encoding == 'rgba8':
        return cv2.cvtColor(a, cv2.COLOR_RGBA2BGR)
    return a


def bgr_to_image(img, stamp, frame_id):
    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height, msg.width = img.shape[:2]
    msg.encoding = 'bgr8'
    msg.step = img.shape[1] * 3
    msg.data = np.ascontiguousarray(img, dtype=np.uint8).tobytes()
    return msg


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('front_topic',   '${t(frontTopic)}')
        self.declare_parameter('right_topic',   '${t(rightTopic)}')
        self.declare_parameter('back_topic',    '${t(backTopic)}')
        self.declare_parameter('left_topic',    '${t(leftTopic)}')
        self.declare_parameter('output_topic',  '${t(outputTopic)}')
        self.declare_parameter('info_topic',    '${t(infoTopic)}')
        self.declare_parameter('valid_topic',   '${t(validTopic)}')
        self.declare_parameter('view_topic',    '${t(viewTopic)}')
        self.declare_parameter('panorama_topic', '${t(panoramaTopic)}')
        self.declare_parameter('rate_hz',       ${pyFloat(rateHz, 10)})
        self.declare_parameter('decode_scale',  ${ds})          # decode JPEGs at 1/N size (faster)
        self.declare_parameter('px_per_m',      ${pyFloat(pxPerM, 150)})
        self.declare_parameter('forward',       ${pyFloat(forward, 1.0)})      # m ahead of the car's centre
        self.declare_parameter('back',          ${pyFloat(back, 0.8)})      # m behind
        self.declare_parameter('side',          ${pyFloat(side, 0.6)})      # m to each side
        self.declare_parameter('camera_model',  '${model}')       # fisheye | pinhole
        self.declare_parameter('intrinsics',    ${pyStr(intrinsics)})   # fx, fy, cx, cy at calib_width
        self.declare_parameter('calib_width',   ${pyFloat(calibWidth, 820)})
        self.declare_parameter('distortion',    ${pyStr(distortion)})   # fisheye k1..k4 | pinhole k1 k2 p1 p2 k3
        self.declare_parameter('cam_height',    ${pyFloat(camHeight, 0.093)})   # m above the ground
        self.declare_parameter('pitch_deg',     ${pyFloat(pitchDeg, 0)})      # all cameras, + = tilted down
        self.declare_parameter('max_angle_deg', ${pyFloat(maxAngleDeg, 78)})     # ignore pixels further off-axis
        self.declare_parameter('max_range',     ${pyFloat(maxRange, 0.9)})      # m: ground further from a camera is left out
        self.declare_parameter('ref_lane_width', ${pyFloat(refLaneWidth, 0.266)})    # m: /bev/view's lane guides (0 = off)
        self.declare_parameter('pose_front',    ${pyStr(poseFront)})   # x, y (m), yaw (deg)[, tilt deg down] in the car frame
        self.declare_parameter('pose_right',    ${pyStr(poseRight)})
        self.declare_parameter('pose_back',     ${pyStr(poseBack)})
        self.declare_parameter('pose_left',     ${pyStr(poseLeft)})
        self.declare_parameter('footprint',     ${pyStr(footprint)})   # x_min, x_max, y_min, y_max blanked (the car)
        self.declare_parameter('white_balance', '${wb}')          # auto | fixed | off (live)
        self.declare_parameter('wb_gains',      ${pyStr(wbGains)})   # B, G, R gains for 'fixed' (live)

        gp = lambda n: self.get_parameter(n).value
        self._g = {
            'px_per_m': float(gp('px_per_m')), 'forward': float(gp('forward')),
            'back': float(gp('back')), 'side': float(gp('side')),
            'camera_model': str(gp('camera_model')),
            'intrinsics': floats(4)(gp('intrinsics')), 'calib_width': float(gp('calib_width')),
            'distortion': [float(x) for x in str(gp('distortion')).split(',') if x.strip()],
            'cam_height': float(gp('cam_height')), 'pitch_deg': float(gp('pitch_deg')),
            'max_angle_deg': float(gp('max_angle_deg')),
            'max_range': float(gp('max_range')), 'ref_lane_width': float(gp('ref_lane_width')),
            'footprint': floats(4)(gp('footprint')),
        }
        for c in CAMS:
            self._g['pose_' + c] = floats(3, 4)(gp('pose_' + c))
        self._scale = max(1, int(gp('decode_scale')))
        self.wb_mode = str(gp('white_balance'))
        self.wb_fixed = floats(3)(gp('wb_gains'))
        self._wb = {c: np.array(self.wb_fixed, np.float32) for c in CAMS}   # current gains per camera
        self._wb_n = {c: 0 for c in CAMS}
        self._dirty = True
        self._maps = None              # [(map1, map2, own_mask) per camera], built for _size
        self._size = None              # (w, h) of the decoded camera images
        self._raw = {c: None for c in CAMS}     # (msg, t_arrival) — decoded lazily at rate_hz
        self._img = {c: None for c in CAMS}     # (BGR, t_arrival) last decoded
        self._seen = {c: 0 for c in CAMS}

        for c in CAMS:
            topic = gp(c + '_topic')
            if topic.endswith('/compressed'):
                self.create_subscription(CompressedImage, topic, lambda m, c=c: self._on_frame(c, m), 2)
            else:
                self.create_subscription(Image, topic, lambda m, c=c: self._on_frame(c, m), 2)
        self._pub = self.create_publisher(Image, gp('output_topic'), 2)
        self._view_pub = self.create_publisher(Image, gp('view_topic'), 2)
        self._pano_pub = self.create_publisher(Image, gp('panorama_topic'), 2)
        self._out_topic = gp('output_topic')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._info_pub = self.create_publisher(String, gp('info_topic'), latched)
        # Which BEV pixels some camera actually sees. The rest (under and right next to
        # the car, beyond max_range) is black in /bev/image but is NOT dark road.
        self._valid_pub = self.create_publisher(Image, gp('valid_topic'), latched)
        self.create_timer(1.0 / max(1.0, float(gp('rate_hz'))), self._tick)
        self.create_timer(5.0, self._report)

        geom = lambda name, conv: (lambda v: self._set(name, v), conv)
        self.add_on_set_parameters_callback(live_params(self, {
            'px_per_m':      geom('px_per_m', lambda v: max(20.0, float(v))),
            'forward':       geom('forward', float),
            'back':          geom('back', float),
            'side':          geom('side', lambda v: max(0.1, float(v))),
            'camera_model':  geom('camera_model', live_choice('fisheye', 'pinhole')),
            'intrinsics':    geom('intrinsics', floats(4)),
            'calib_width':   geom('calib_width', float),
            'distortion':    geom('distortion', lambda v: [float(x) for x in str(v).split(',') if x.strip()]),
            'cam_height':    geom('cam_height', float),
            'pitch_deg':     geom('pitch_deg', float),
            'max_angle_deg': geom('max_angle_deg', float),
            'max_range':     geom('max_range', lambda v: max(0.2, float(v))),
            'ref_lane_width': geom('ref_lane_width', float),
            'pose_front':    geom('pose_front', floats(3, 4)),
            'pose_right':    geom('pose_right', floats(3, 4)),
            'pose_back':     geom('pose_back', floats(3, 4)),
            'pose_left':     geom('pose_left', floats(3, 4)),
            'footprint':     geom('footprint', floats(4)),
            'white_balance': ('wb_mode', live_choice('auto', 'fixed', 'off')),
            'wb_gains':      ('wb_fixed', floats(3)),
        }))
        self.get_logger().info(
            f'Surround BEV: {", ".join(gp(c + "_topic") for c in CAMS)} -> {gp("output_topic")} '
            f'({self._g["camera_model"]}, {self._g["px_per_m"]:.0f} px/m)')

    def _set(self, name, value):
        self._g[name] = value
        self._dirty = True

    # ── input ────────────────────────────────────────────────────────────────
    def _on_frame(self, cam, msg):
        self._raw[cam] = (msg, time.monotonic())   # decode later, only at rate_hz

    def _decode(self, msg):
        if isinstance(msg, CompressedImage):
            flag = {2: cv2.IMREAD_REDUCED_COLOR_2, 4: cv2.IMREAD_REDUCED_COLOR_4,
                    8: cv2.IMREAD_REDUCED_COLOR_8}.get(self._scale, cv2.IMREAD_COLOR)
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), flag)
            if img is not None and flag == cv2.IMREAD_COLOR and self._scale > 1:
                img = cv2.resize(img, (img.shape[1] // self._scale, img.shape[0] // self._scale),
                                 interpolation=cv2.INTER_AREA)
            return img
        img = image_to_bgr(msg)
        if self._scale > 1:
            img = cv2.resize(img, (img.shape[1] // self._scale, img.shape[0] // self._scale),
                             interpolation=cv2.INTER_AREA)
        return img

    # ── colour ───────────────────────────────────────────────────────────────
    def white_balance(self, cam, img):
        if self.wb_mode == 'off':
            return img
        if self.wb_mode == 'fixed':
            gains = np.array(self.wb_fixed, np.float32)
        else:
            self._wb_n[cam] += 1
            if self._wb_n[cam] % WB_EVERY == 1:
                # Bright pixels in the lower half (the ground: floor, kerbs, lane paint) are
                # neutral in reality; the gains that make their mean grey remove the cast.
                low = img[img.shape[0] // 2:].reshape(-1, 3).astype(np.float32)
                v = low.max(axis=1)
                sel = low[v >= max(100.0, float(np.percentile(v, 70)))]
                if len(sel) > 200:
                    m = sel.mean(axis=0)
                    target = np.clip(m.mean() / np.maximum(m, 1.0), 0.6, 1.6)
                    self._wb[cam] = (1 - WB_ALPHA) * self._wb[cam] + WB_ALPHA * target
            gains = self._wb[cam]
        return cv2.convertScaleAbs(img.astype(np.float32) * gains.reshape(1, 1, 3))

    # ── geometry: ground point -> pixel, once per camera ─────────────────────
    def _grid(self):
        g = self._g
        ppm = g['px_per_m']
        w = int(round(2.0 * g['side'] * ppm))
        h = int(round((g['forward'] + g['back']) * ppm))
        cols, rows = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
        x = g['forward'] - (rows + 0.5) / ppm
        y = g['side'] - (cols + 0.5) / ppm
        return w, h, x, y

    def project(self, cam, x, y, img_w, img_h):
        """Ground points (x fwd, y left, z = 0; car frame) -> (u, v, off-axis angle, valid)."""
        g = self._g
        pose = g['pose_' + cam]
        px, py, yaw_deg = pose[:3]
        tilt = pose[3] if len(pose) > 3 else 0.0       # this camera's own tilt on top of pitch_deg
        yaw, pitch = math.radians(yaw_deg), math.radians(g['pitch_deg'] + tilt)
        # Camera axes in the car frame: z_c optical axis, x_c image right, y_c image down.
        zc = np.array([math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), -math.sin(pitch)])
        xc = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
        yc = np.cross(zc, xc)
        dx, dy, dz = x - px, y - py, -g['cam_height']
        X = dx * xc[0] + dy * xc[1] + dz * xc[2]
        Y = dx * yc[0] + dy * yc[1] + dz * yc[2]
        Z = dx * zc[0] + dy * zc[1] + dz * zc[2]
        s = img_w / g['calib_width']
        fx, fy, cx, cy = (v * s for v in g['intrinsics'])
        k = list(g['distortion']) + [0.0] * 5
        r = np.sqrt(X * X + Y * Y)
        theta = np.arctan2(r, Z)                   # angle off the optical axis
        valid = (theta < math.radians(g['max_angle_deg'])) & (np.hypot(dx, dy) <= g['max_range'])
        if g['camera_model'] == 'fisheye':
            t2 = theta * theta
            td = theta * (1 + k[0] * t2 + k[1] * t2 ** 2 + k[2] * t2 ** 3 + k[3] * t2 ** 4)
            rr = np.maximum(r, 1e-9)
            u = fx * td * X / rr + cx
            v = fy * td * Y / rr + cy
        else:
            valid &= Z > 1e-3
            Zs = np.where(Z > 1e-3, Z, 1.0)
            xn, yn = X / Zs, Y / Zs
            r2 = xn * xn + yn * yn
            radial = 1 + k[0] * r2 + k[1] * r2 ** 2 + k[4] * r2 ** 3
            xd = xn * radial + 2 * k[2] * xn * yn + k[3] * (r2 + 2 * xn * xn)
            yd = yn * radial + k[2] * (r2 + 2 * yn * yn) + 2 * k[3] * xn * yn
            u, v = fx * xd + cx, fy * yd + cy
        valid &= (u >= 0) & (u <= img_w - 1) & (v >= 0) & (v <= img_h - 1)
        return u, v, theta, valid

    def _build(self, img_w, img_h):
        w, h, x, y = self._grid()
        fx0, fx1, fy0, fy1 = self._g['footprint']
        car = (x >= fx0) & (x <= fx1) & (y >= fy0) & (y <= fy1)
        proj = [self.project(c, x, y, img_w, img_h) for c in CAMS]
        theta = np.stack([np.where(p[3], p[2], np.inf) for p in proj])
        owner = np.where(np.isfinite(theta).any(axis=0), theta.argmin(axis=0), -1)
        owner[car] = -1
        maps, full, weights = [], [], []
        max_t = math.radians(self._g['max_angle_deg'])
        for i, (u, v, th, ok) in enumerate(proj):
            own = owner == i
            m1, m2 = cv2.convertMaps(np.where(own, u, -1).astype(np.float32),
                                     np.where(own, v, -1).astype(np.float32), cv2.CV_16SC2)
            maps.append((m1, m2, own))
            # /bev/view: every camera that sees a pixel, weighted toward its optical axis
            # (soft seams instead of hard cuts: fine for people, too blurry for lane fitting).
            ok = ok & ~car
            f1, f2 = cv2.convertMaps(np.where(ok, u, -1).astype(np.float32),
                                     np.where(ok, v, -1).astype(np.float32), cv2.CV_16SC2)
            full.append((f1, f2))
            weights.append(np.where(ok, np.clip(max_t - th, 0.0, None), 0.0).astype(np.float32))
        wsum = np.maximum(sum(weights), 1e-6)
        self._blend = [(f1, f2, (wt / wsum)[..., None]) for (f1, f2), wt in zip(full, weights)]
        self._maps, self._size, self._dirty = maps, (img_w, img_h), False
        self._bev_shape = (h, w)
        g = self._g
        info = {
            'px_per_m': g['px_per_m'], 'forward': g['forward'], 'back': g['back'], 'side': g['side'],
            'width': w, 'height': h,
            'car_px': [g['side'] * g['px_per_m'], g['forward'] * g['px_per_m']],   # (col, row) of the car's centre
            'footprint': g['footprint'],
            'coverage': {c: round(float((owner == i).mean()), 3) for i, c in enumerate(CAMS)},
        }
        self._info_pub.publish(String(data=json.dumps(info)))
        vm = Image()
        vm.header.frame_id = 'base_link'
        vm.height, vm.width, vm.encoding, vm.step = h, w, 'mono8', w
        vm.data = np.where(owner >= 0, 255, 0).astype(np.uint8).tobytes()
        self._valid_pub.publish(vm)
        self.get_logger().info(f'BEV maps built: {w}x{h} px from {img_w}x{img_h} images, coverage {info["coverage"]}')

    # ── output ───────────────────────────────────────────────────────────────
    def _tick(self):
        now = time.monotonic()
        for c in CAMS:
            raw = self._raw[c]
            if raw is None:
                continue
            msg, t_in = raw
            self._raw[c] = None
            try:
                img = self._decode(msg)
            except Exception as e:                       # noqa: BLE001 — one bad frame mustn't stop the node
                self.get_logger().warn(f'{c}: cannot decode frame ({e})', throttle_duration_sec=5.0)
                continue
            if img is not None:
                self._img[c] = (self.white_balance(c, img), t_in)
                self._seen[c] += 1
        live = {c: v[0] for c, v in self._img.items() if v is not None and now - v[1] < STALE_S}
        if not live:
            return
        h0, w0 = next(iter(live.values())).shape[:2]
        if self._dirty or self._size != (w0, h0):
            self._build(w0, h0)
        out = np.zeros(self._bev_shape + (3,), np.uint8)
        for c, (m1, m2, own) in zip(CAMS, self._maps):
            img = live.get(c)
            if img is None or img.shape[:2] != (h0, w0):
                continue
            warped = cv2.remap(img, m1, m2, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
            np.copyto(out, warped, where=own[..., None])
        stamp = self.get_clock().now().to_msg()
        self._pub.publish(bgr_to_image(out, stamp, 'base_link'))
        if self._view_pub.get_subscription_count() > 0:
            self._view_pub.publish(bgr_to_image(self.view(live, h0, w0), stamp, 'base_link'))
        if self._pano_pub.get_subscription_count() > 0:
            self._pano_pub.publish(bgr_to_image(self.panorama(live, h0, w0), stamp, 'base_link'))

    # ── for people ───────────────────────────────────────────────────────────
    def view(self, live, h0, w0):
        """Blended top-down view, 2x, with a 10 cm grid, the car and lane guides."""
        acc = np.zeros(self._bev_shape + (3,), np.float32)
        for c, (f1, f2, wt) in zip(CAMS, self._blend):
            img = live.get(c)
            if img is None or img.shape[:2] != (h0, w0):
                continue
            acc += cv2.remap(img, f1, f2, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT).astype(np.float32) * wt
        k = 2
        out = cv2.resize(np.clip(acc, 0, 255).astype(np.uint8), None, fx=k, fy=k, interpolation=cv2.INTER_LINEAR)
        g = self._g
        ppm = g['px_per_m'] * k
        H, W = out.shape[:2]
        px = lambda x, y: (int(round((g['side'] - y) * ppm)), int(round((g['forward'] - x) * ppm)))
        grid = out.copy()
        for i in range(-20, 21):
            d = i * 0.1
            col = (120, 120, 120) if i % 5 == 0 else (70, 70, 70)
            if -g['back'] <= d <= g['forward']:
                cv2.line(grid, (0, px(d, 0)[1]), (W, px(d, 0)[1]), col, 1)
            if -g['side'] <= d <= g['side']:
                cv2.line(grid, (px(0, d)[0], 0), (px(0, d)[0], H), col, 1)
        out = cv2.addWeighted(grid, 0.45, out, 0.55, 0)
        for d in (0.5, -0.5):
            if -g['back'] <= d <= g['forward']:
                cv2.putText(out, f'{d:+.1f} m', (4, px(d, 0)[1] - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                            (200, 200, 200), 1, cv2.LINE_AA)
        ref = g['ref_lane_width']
        if ref > 0:                                  # where a centred car's lane edges are
            for y in (ref / 2, -ref / 2):
                for x0 in np.arange(-g['back'], g['forward'], 0.08):
                    cv2.line(out, px(x0, y), px(min(x0 + 0.04, g['forward']), y), (0, 210, 255), 1, cv2.LINE_AA)
        x0, x1, y0, y1 = g['footprint']
        cv2.rectangle(out, px(x1, y0), px(x0, y1), (60, 60, 60), -1)
        cv2.rectangle(out, px(x1, y0), px(x0, y1), (200, 160, 60), 1)
        cv2.arrowedLine(out, px(x0 + 0.08, 0), px(x1 - 0.04, 0), (200, 160, 60), 2, tipLength=0.08)
        for c in CAMS:
            cx, cy = g['pose_' + c][:2]
            cv2.circle(out, px(cx, cy), 4, (0, 210, 255), -1)
            cv2.putText(out, c[0].upper(), (px(cx, cy)[0] - 4, px(cx, cy)[1] - 7),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 210, 255), 1, cv2.LINE_AA)
        return out

    def panorama(self, live, h0, w0):
        """Quanser's 360 vision layout: back | left | FRONT | right | back, front in the middle."""
        def cam(c):
            img = live.get(c)
            if img is None or img.shape[:2] != (h0, w0):
                img = np.zeros((h0, w0, 3), np.uint8)
                cv2.putText(img, 'no frames', (10, h0 // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 1)
            return img.copy()
        back = cam('back')
        pieces = [(back[:, w0 // 2:], 'BACK'), (cam('left'), 'LEFT'), (cam('front'), 'FRONT'),
                  (cam('right'), 'RIGHT'), (back[:, :w0 // 2], 'BACK')]
        gap = np.zeros((h0, 6, 3), np.uint8)
        strip = []
        for img, label in pieces:
            img = np.ascontiguousarray(img)
            cv2.putText(img, label, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, label, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 210, 255), 1, cv2.LINE_AA)
            strip += [img, gap]
        return np.hstack(strip[:-1])

    def _report(self):
        n = self.count_publishers(self._out_topic)
        if n > 1:
            self.get_logger().warn(f'{n} nodes publish {self._out_topic} - stop the extra Surround BEV '
                                   f'(their frames mix and the view flickers)')
        fps = {c: self._seen[c] / 5.0 for c in CAMS}
        self._seen = {c: 0 for c in CAMS}
        if self.wb_mode == 'auto':
            self.get_logger().info('white balance B,G,R: ' + '  '.join(
                f'{c} {g[0]:.2f},{g[1]:.2f},{g[2]:.2f}' for c, g in self._wb.items()), throttle_duration_sec=30.0)
        missing = [c for c in CAMS if fps[c] == 0]
        if missing:
            self.get_logger().warn(f'no frames from: {", ".join(missing)} (those areas stay black)')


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
