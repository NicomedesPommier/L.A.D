// Perception nodes: lane detection (OpenCV) + LIDAR obstacle detector.

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

// Sector centre (deg, CCW from the car's front) and default half-width.
const SECTOR_DEGS = {
  front: { centreDeg:    0, halfDeg:  30 },
  left:  { centreDeg:   90, halfDeg:  30 },
  rear:  { centreDeg:  180, halfDeg:  30 },
  right: { centreDeg:  270, halfDeg:  30 },
  all:   { centreDeg:    0, halfDeg: 180 },
};

export const LANE_METHODS = ["hsv", "canny", "combined", "birdseye", "onnx"];
export const LANE_HSV_PRESETS = ["white+yellow", "white", "yellow"];

export function generateLaneDetectionCode(d) {
  if (!d) return "";

  const {
    nodeName      = "lane_detector",
    cameraTopic   = "/camera/csi_front/image/compressed",
    outputTopic   = "/lane_detection/image",
    laneTopic     = "/lane_center",
    method        = "combined",
    roiTop        = 45,
    cannyLow      = 50,
    cannyHigh     = 150,
    hsvPreset     = "white+yellow",
    minLineLen    = 40,
    maxLineGap    = 20,
    modelPath     = "/models/lane_net.onnx",
    laneWidth     = 0.27,
    lookahead     = 0.35,
    cameraHeight  = 0.086,
    cameraFovV    = 70,
    cameraPitch   = 0,
    brightMin     = 100,
    canvasId,
  } = d;

  const isQCarMode = d?.isQCarMode || false;
  const ctx = { canvasId, isQCarMode };

  const internalCameraTopic = enforceWorkspace(cameraTopic, ctx);
  const internalOutputTopicTmp = enforceWorkspace(outputTopic, ctx);
  const internalOutputTopic = internalOutputTopicTmp.replace(/\/compressed$/, '') + '/compressed';
  const internalLaneTopic = enforceWorkspace(laneTopic, ctx);

  const cameraIsCompressed = internalCameraTopic.endsWith('/compressed');

  const className = pascalCase(nodeName);
  const algo = LANE_METHODS.includes(method) ? method : "combined";
  const preset = LANE_HSV_PRESETS.includes(hsvPreset) ? hsvPreset : "white+yellow";
  const choices = (list) => `live_choice(${list.map((m) => `'${m}'`).join(", ")})`;

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Lane Detection Node
# Camera  : ${cameraTopic}
# Method  : ${algo} (live) · options: ${LANE_METHODS.join(" | ")}
#   hsv, canny, combined  colour / edges in the image + Hough lines (bottom ${roiTop}%)
#   birdseye              flatten the view with the camera geometry → sliding
#                         windows find the lane edges → fit a curve (metric)
#   onnx                  a neural network paints the lane (${modelPath}),
#                         then the same bird's-eye fit reads the centre from it
# Outputs : ${outputTopic}/compressed  (annotated JPEG; the raw Image on ${outputTopic} only while watched)
#           ${laneTopic}  (Float32 offset, range −1..+1, + = lane is to the right)
# =============================================================================

import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
${LIVE_PARAMS_IMPORT_PY}
from sensor_msgs.msg import Image, CompressedImage${cameraIsCompressed ? "" : "\nfrom cv_bridge import CvBridge"}
from std_msgs.msg import Float32

HSV_RANGES = {
    'white':  [((0, 0, 180), (255, 40, 255))],
    'yellow': [((15, 80, 80), (40, 255, 255))],
}
HSV_RANGES['white+yellow'] = HSV_RANGES['white'] + HSV_RANGES['yellow']

# Bird's-eye view: a metric top-down image of the ground ahead of the camera.
BEV_SCALE = 200.0    # px per metre
BEV_HALF  = 0.6      # m left/right of the camera
BEV_FAR   = 0.85     # m ahead of the camera (kerbs near the horizon only mislead)
BEV_BANDS = 14       # sliding windows, near to far


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('method',            '${algo}')
        self.declare_parameter('camera_topic',      '${internalCameraTopic}')
        self.declare_parameter('output_topic',      '${internalOutputTopic}')
        self.declare_parameter('lane_topic',        '${internalLaneTopic}')
        self.declare_parameter('roi_top_percent',   ${roiTop})
        self.declare_parameter('canny_low',         ${cannyLow})
        self.declare_parameter('canny_high',        ${cannyHigh})
        self.declare_parameter('hsv_preset',        '${preset}')
        self.declare_parameter('min_line_length',   ${minLineLen})
        self.declare_parameter('max_line_gap',      ${maxLineGap})
        self.declare_parameter('model_path',        '${String(modelPath).replace(/'/g, "")}')
        self.declare_parameter('lane_width',        ${pyFloat(laneWidth, 0.27)})      # m
        self.declare_parameter('lookahead',         ${pyFloat(lookahead, 0.35)})      # m ahead of the camera
        self.declare_parameter('camera_height',     ${pyFloat(cameraHeight, 0.086)})  # m above the ground
        self.declare_parameter('camera_fov_v',      ${pyFloat(cameraFovV, 70)})       # degrees, vertical
        self.declare_parameter('camera_pitch',      ${pyFloat(cameraPitch, 0)})       # degrees, + = tilted down
        self.declare_parameter('bright_min',        ${pyFloat(brightMin, 100)})       # birdseye: darkest "not road" grey

        cam_topic  = self.get_parameter('camera_topic').value
        out_topic  = self.get_parameter('output_topic').value
        lane_topic = self.get_parameter('lane_topic').value
        self.method      = self.get_parameter('method').value
        self.roi_top     = self.get_parameter('roi_top_percent').value
        self.canny_low   = self.get_parameter('canny_low').value
        self.canny_high  = self.get_parameter('canny_high').value
        self.hsv_preset  = self.get_parameter('hsv_preset').value
        self.min_line_len = self.get_parameter('min_line_length').value
        self.max_line_gap = self.get_parameter('max_line_gap').value
        self.model_path  = self.get_parameter('model_path').value
        self.lane_width  = float(self.get_parameter('lane_width').value)
        self.lookahead   = float(self.get_parameter('lookahead').value)
        self.cam_height  = float(self.get_parameter('camera_height').value)
        self.cam_fov     = float(self.get_parameter('camera_fov_v').value)
        self.cam_pitch   = float(self.get_parameter('camera_pitch').value)
        self.bright_min  = float(self.get_parameter('bright_min').value)

        self._bev_key = None     # geometry the cached bird's-eye homography was built for
        self._centre = None      # lane centre (BEV column) at the nearest window, last frame
        self._session = None     # onnxruntime session, loaded on first use
        self._model_error = None

${liveParamsInitPy({
    method:          ["lambda v: self._switch_method(v)", choices(LANE_METHODS)],
    roi_top_percent: ["'roi_top'", "lambda v: min(max(float(v), 1.0), 100.0)"],
    canny_low:       ["'canny_low'", "float"],
    canny_high:      ["'canny_high'", "float"],
    hsv_preset:      ["'hsv_preset'", choices(LANE_HSV_PRESETS)],
    min_line_length: ["'min_line_len'", "float"],
    max_line_gap:    ["'max_line_gap'", "float"],
    model_path:      ["lambda v: self._switch_model(v)", "str"],
    lane_width:      ["'lane_width'", "float"],
    lookahead:       ["'lookahead'", "float"],
    camera_height:   ["'cam_height'", "float"],
    camera_fov_v:    ["'cam_fov'", "float"],
    camera_pitch:    ["'cam_pitch'", "float"],
    bright_min:      ["'bright_min'", "float"],
  })}

        ${cameraIsCompressed ? "" : "self.bridge = CvBridge()\n        "}
        self.sub = self.create_subscription(
            ${cameraIsCompressed ? "CompressedImage" : "Image"}, cam_topic, self.image_callback, 10)

        # Publish a CompressedImage so the frontend RosRxPanel can render it directly
        self.pub_image = self.create_publisher(CompressedImage, out_topic,  10)
        # ...and the raw image on the base topic, only while someone watches it.
        # web_video_server (the QCar Viz tab) only streams a topic whose base name
        # exists, and can then scale it down for Wi-Fi. Built by hand: no cv_bridge.
        raw_topic = out_topic[:-len('/compressed')] if out_topic.endswith('/compressed') else out_topic + '/raw'
        self.pub_raw   = self.create_publisher(Image, raw_topic, 10)
        self.pub_lane  = self.create_publisher(Float32,         lane_topic, 10)

        self.get_logger().info(
            f'Lane detector ready — method: {self.method}'
            f' | camera: {cam_topic}'
            f' | output: {out_topic}'
            f' | lane: {lane_topic}'
        )

    def _switch_method(self, method):
        self.method = method
        self._centre = None

    def _switch_model(self, path):
        self.model_path = path
        self._session, self._model_error = None, None

    # ── hsv / canny / combined: lines in the image ───────────────────────────
    def apply_roi(self, img):
        """Trapezoidal mask — keeps only the bottom roi_top % of the image."""
        h, w = img.shape[:2]
        y_top = int(h * (1.0 - self.roi_top / 100.0))
        pts   = np.array([[
            (int(w * 0.05), h),
            (int(w * 0.35), y_top),
            (int(w * 0.65), y_top),
            (int(w * 0.95), h),
        ]], dtype=np.int32)
        mask = np.zeros_like(img)
        cv2.fillPoly(mask, pts, 255 if img.ndim == 2 else (255, 255, 255))
        return cv2.bitwise_and(img, mask)

    def fit_lines(self, edges, shape):
        """Detect Hough segments, split into left/right, fit one line each."""
        h, w = shape[:2]
        raw = cv2.HoughLinesP(
            edges, rho=1, theta=np.pi / 180, threshold=40,
            minLineLength=self.min_line_len, maxLineGap=self.max_line_gap)

        left_pts, right_pts = [], []
        if raw is not None:
            for seg in raw:
                x1, y1, x2, y2 = seg[0]
                if x2 == x1:
                    continue
                slope = (y2 - y1) / (x2 - x1)
                if abs(slope) < 0.3:
                    continue
                (left_pts if slope < 0 else right_pts).extend([(x1, y1), (x2, y2)])

        y_bot = h
        y_top = int(h * (1.0 - self.roi_top / 100.0))

        def make_line(pts):
            if len(pts) < 2:
                return None
            arr = np.array(pts, dtype=np.float32)
            [vx, vy, cx, cy] = cv2.fitLine(arr, cv2.DIST_L2, 0, 0.01, 0.01)
            s = float(vy) / (float(vx) + 1e-9)
            return (int(float(cx) + (y_bot - float(cy)) / s), y_bot,
                    int(float(cx) + (y_top - float(cy)) / s), y_top)

        return make_line(left_pts), make_line(right_pts)

    def detect_hough(self, frame, output):
        h, w = frame.shape[:2]
        use_hsv, use_canny = self.method != 'canny', self.method != 'hsv'
        if use_hsv:
            # ── HSV colour mask ──────────────────────────────────────────────
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            color_mask = np.zeros((h, w), np.uint8)
            for lo, hi in HSV_RANGES[self.hsv_preset]:
                color_mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        if use_canny:
            # ── Canny edge detection ─────────────────────────────────────────
            src = cv2.bitwise_and(frame, frame, mask=color_mask) if use_hsv else frame
            blurred = cv2.GaussianBlur(cv2.cvtColor(src, cv2.COLOR_BGR2GRAY), (5, 5), 0)
            edges = cv2.Canny(blurred, self.canny_low, self.canny_high)
        else:
            edges = color_mask     # use the colour mask directly as edge source

        left_line, right_line = self.fit_lines(self.apply_roi(edges), frame.shape)

        lane_cx     = w / 2.0
        lines_found = 0
        for line in (left_line, right_line):
            if line:
                cv2.line(output, (line[0], line[1]), (line[2], line[3]), (0, 255, 255), 3)
                lines_found += 1

        if left_line and right_line:
            lane_cx = (left_line[0] + right_line[0]) / 2.0
            poly = np.array([
                [left_line[0],  left_line[1]],
                [left_line[2],  left_line[3]],
                [right_line[2], right_line[3]],
                [right_line[0], right_line[1]],
            ], np.int32)
            overlay = output.copy()
            cv2.fillPoly(overlay, [poly], (0, 229, 255))
            cv2.addWeighted(overlay, 0.18, output, 0.82, 0, output)

        y_top = int(h * (1.0 - self.roi_top / 100.0))
        cx    = int(lane_cx)
        cv2.line(output,   (cx, h), (cx, y_top), (0, 200, 255), 2)
        cv2.circle(output, (cx, h - 10), 5, (0, 200, 255), -1)
        return (lane_cx - w / 2.0) / (w / 2.0), f'lines: {lines_found}'

    # ── birdseye geometry ────────────────────────────────────────────────────
    def ground_to_pixel(self, depth, lateral, w, h):
        """Ground point (depth m ahead, lateral m to the right) → image pixel."""
        f = (h / 2.0) / math.tan(math.radians(self.cam_fov) / 2.0)
        p = math.radians(self.cam_pitch)
        zc = depth * math.cos(p) + self.cam_height * math.sin(p)
        yc = self.cam_height * math.cos(p) - depth * math.sin(p)
        return w / 2.0 + f * lateral / zc, h / 2.0 + f * yc / zc

    def bev_setup(self, w, h):
        key = (w, h, self.cam_height, self.cam_fov, self.cam_pitch)
        if key == self._bev_key:
            return
        self._bev_key = key
        down = math.radians(self.cam_fov) / 2.0 + math.radians(self.cam_pitch)
        self._near = self.cam_height / math.tan(down)    # nearest visible ground
        self._bev_w = int(2 * BEV_HALF * BEV_SCALE)
        self._bev_h = int((BEV_FAR - self._near) * BEV_SCALE)
        corners = [(0, 0), (self._bev_w - 1, 0), (self._bev_w - 1, self._bev_h - 1), (0, self._bev_h - 1)]
        pix = [self.ground_to_pixel(self.row_to_depth(r), self.col_to_lateral(c), w, h) for c, r in corners]
        self._to_bev = cv2.getPerspectiveTransform(np.float32(pix), np.float32(corners))
        self._half_fov_ratio = (w / 2.0) / ((h / 2.0) / math.tan(math.radians(self.cam_fov) / 2.0))

    def row_to_depth(self, row):
        return BEV_FAR - row / BEV_SCALE

    def col_to_lateral(self, col):
        return (col - self._bev_w / 2.0) / BEV_SCALE

    def lateral_to_col(self, lateral):
        return lateral * BEV_SCALE + self._bev_w / 2.0

    def fit_lane(self, bev, find_edges):
        """Sliding windows near → far: find_edges gives each window's left/right lane edge."""
        half_lane = self.lane_width / 2.0 * BEV_SCALE
        step = self._bev_h / float(BEV_BANDS)
        centre = self._centre if self._centre is not None else self._bev_w / 2.0
        first = None
        left, right = [], []        # (depth, column)
        for b in range(BEV_BANDS):
            r1 = int(self._bev_h - b * step)
            r0 = int(self._bev_h - (b + 1) * step)
            depth = self.row_to_depth((r0 + r1) / 2.0)
            profile = bev[r0:r1].mean(axis=0) > 77     # 30 % of the window's height
            xl, xr = find_edges(profile, centre, depth)
            if xl is not None:
                left.append((depth, xl))
            if xr is not None:
                right.append((depth, xr))
            if xl is not None and xr is not None and xr - xl < 1.6 * 2 * half_lane:
                seen = (xl + xr) / 2.0
            elif xl is not None:
                seen = xl + half_lane
            elif xr is not None:
                seen = xr - half_lane
            else:
                continue
            centre = 0.5 * centre + 0.5 * seen    # follow the lane as it curves
            if first is None:
                first = centre
        self._centre = first

        def poly(pts):
            if len(pts) < 3:
                return None
            d, x = np.array(pts).T
            if d.max() < self.lookahead - 0.08 or d.min() > self.lookahead + 0.08:
                return None      # the edge isn't seen near the lookahead: don't extrapolate
            return np.poly1d(np.polyfit(d, x, 2 if len(pts) >= 6 else 1))

        return poly(left), poly(right), len(left), len(right)

    def lane_offset(self, fl, fr, nl, nr, output):
        """Lane centre at the lookahead distance, as −1..+1; draws the fit on the image."""
        h, w = output.shape[:2]
        half_lane = self.lane_width / 2.0 * BEV_SCALE
        if fl is None and fr is None:
            return 0.0, 'lane: none'
        def centre_at(d):
            if fl is not None and fr is not None and fr(d) - fl(d) < 3.2 * half_lane:
                return (fl(d) + fr(d)) / 2.0
            if fl is not None and (fr is None or nl >= nr):
                return fl(d) + half_lane
            return fr(d) - half_lane
        depths = np.linspace(self._near + 0.02, min(BEV_FAR, self.lookahead + 0.25), 12)
        for fit, col in ((fl, (0, 255, 255)), (fr, (0, 255, 255)), (centre_at, (0, 200, 255))):
            if fit is None:
                continue
            line = [self.ground_to_pixel(d, self.col_to_lateral(float(fit(d))), w, h) for d in depths]
            cv2.polylines(output, [np.int32(line)], False, col, 2)
        lateral = self.col_to_lateral(float(centre_at(self.lookahead)))
        u, v = self.ground_to_pixel(self.lookahead, lateral, w, h)
        cv2.circle(output, (int(u), int(v)), 5, (0, 200, 255), -1)
        # Same scale as the image methods: 1.0 = half the image width at its bottom row.
        return lateral / (self.cam_height * w / float(h)), f'{lateral * 100:+.1f} cm'

    def inset(self, output, bev):
        """Small bird's-eye picture in the corner, so you can see what the fit sees."""
        small = cv2.resize(bev, (80, int(80 * self._bev_h / self._bev_w)))
        output[:small.shape[0], -80:] = cv2.cvtColor(small, cv2.COLOR_GRAY2BGR)

    # ── birdseye: bright things on dark road → sliding windows ───────────────
    def bright_mask(self, frame):
        """Lane paint and kerbs: yellow, or brighter than the road (Otsu, at least bright_min)."""
        gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (3, 3), 0)
        h = gray.shape[0]
        otsu, _ = cv2.threshold(gray[h // 2:], 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        mask = (gray >= max(otsu, self.bright_min)).astype(np.uint8) * 255
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        return mask | cv2.inRange(hsv, np.array((15, 80, 80), np.uint8), np.array((40, 255, 255), np.uint8))

    def line_edges(self, profile, centre, depth):
        """Scan out from the lane centre to the first bright column on each side."""
        reach = int(0.75 * self.lane_width * BEV_SCALE)
        c = int(np.clip(centre, 0, len(profile) - 1))
        if profile[c]:
            return None, None
        l = profile[max(0, c - reach):c]
        r = profile[c + 1:c + 1 + reach]
        xl = c - 1 - int(np.argmax(l[::-1])) if l.any() else None
        xr = c + 1 + int(np.argmax(r)) if r.any() else None
        return xl, xr

    def detect_birdseye(self, frame, output):
        h, w = frame.shape[:2]
        self.bev_setup(w, h)
        mask = self.bright_mask(frame)
        mask[:int(h * 0.5) + 2] = 0        # above the horizon there is no ground
        bev = cv2.warpPerspective(mask, self._to_bev, (self._bev_w, self._bev_h), flags=cv2.INTER_LINEAR)
        fl, fr, nl, nr = self.fit_lane(bev, self.line_edges)
        offset, label = self.lane_offset(fl, fr, nl, nr, output)
        self.inset(output, bev)
        return offset, label

    # ── onnx: a network paints the lane → read the centre from the paint ─────
    def load_model(self):
        if self._session is not None or self._model_error is not None:
            return
        try:
            import onnxruntime as ort
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 2          # the container is shared
            self._session = ort.InferenceSession(self.model_path, opts, providers=['CPUExecutionProvider'])
            inp = self._session.get_inputs()[0]
            self._input_name, self._input_shape = inp.name, inp.shape
            self.get_logger().info(f'Lane model loaded: {self.model_path} (input {inp.shape})')
        except Exception as exc:                   # missing file, bad model, no onnxruntime
            self._model_error = str(exc)
            self.get_logger().error(f'Cannot load the lane model {self.model_path}: {exc}')

    def run_model(self, frame):
        """Lane probability map (0..1) with the frame's size. Model: NCHW RGB 0..1 in, mask out."""
        h, w = frame.shape[:2]
        mh, mw = self._input_shape[2], self._input_shape[3]
        size = (mw if isinstance(mw, int) else w, mh if isinstance(mh, int) else h)
        rgb = cv2.cvtColor(cv2.resize(frame, size), cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        out = self._session.run(None, {self._input_name: rgb.transpose(2, 0, 1)[None]})[0]
        out = np.squeeze(out, axis=0)
        if out.ndim == 3 and out.shape[0] > 1:     # classes first: softmax, take the last class
            e = np.exp(out - out.max(axis=0, keepdims=True))
            out = e[-1] / e.sum(axis=0)
        else:
            out = np.squeeze(out)
            if out.min() < 0.0 or out.max() > 1.0:  # raw logits
                out = 1.0 / (1.0 + np.exp(-out))
        return cv2.resize(out.astype(np.float32), (w, h))

    def mask_edges(self, profile, centre, depth):
        """The painted stretch around the centre; a side cut off by the camera's view doesn't count."""
        n = len(profile)
        c = int(np.clip(centre, 0, n - 1))
        if not profile[c]:
            on = np.flatnonzero(profile)
            if on.size == 0 or abs(on - c).min() > 0.5 * self.lane_width * BEV_SCALE:
                return None, None
            c = int(on[np.argmin(abs(on - c))])
        off_l = np.flatnonzero(~profile[:c])
        off_r = np.flatnonzero(~profile[c:])
        a = int(off_l[-1]) + 1 if off_l.size else 0
        b = c + int(off_r[0]) - 1 if off_r.size else n - 1
        view = self.lateral_to_col(0.0), depth * self._half_fov_ratio * BEV_SCALE
        return (a if a > view[0] - view[1] + 2 else None), (b if b < view[0] + view[1] - 2 else None)

    def detect_onnx(self, frame, output):
        h, w = frame.shape[:2]
        self.load_model()
        if self._session is None:
            cv2.putText(output, 'NO MODEL', (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            return 0.0, 'model failed'
        self.bev_setup(w, h)
        mask = (self.run_model(frame) > 0.5).astype(np.uint8) * 255
        output[mask > 0] = (0.65 * output[mask > 0] + 0.35 * np.array((0, 255, 0))).astype(np.uint8)
        bev = cv2.warpPerspective(mask, self._to_bev, (self._bev_w, self._bev_h), flags=cv2.INTER_LINEAR)
        fl, fr, nl, nr = self.fit_lane(bev, self.mask_edges)
        offset, label = self.lane_offset(fl, fr, nl, nr, output)
        self.inset(output, bev)
        return offset, label

    # ── every frame ──────────────────────────────────────────────────────────
    def image_callback(self, msg):
        try:
            ${cameraIsCompressed
              ? `# CompressedImage — decode with OpenCV directly (no cv_bridge needed)
            np_arr = np.frombuffer(msg.data, np.uint8)
            frame  = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)`
              : `frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')`}
        except Exception as exc:
            self.get_logger().error(f'decode error: {exc}')
            return
        if frame is None:
            return

        output = frame.copy()
        t0 = time.monotonic()
        if self.method == 'birdseye':
            offset, label = self.detect_birdseye(frame, output)
        elif self.method == 'onnx':
            offset, label = self.detect_onnx(frame, output)
        else:
            offset, label = self.detect_hough(frame, output)
        ms = (time.monotonic() - t0) * 1000.0

        cv2.putText(output, f'{self.method} {offset:+.2f}  {label}  {ms:.0f} ms',
                    (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 229, 255), 1, cv2.LINE_AA)

        out_msg              = CompressedImage()
        out_msg.header.stamp = self.get_clock().now().to_msg()
        out_msg.format       = 'bgr8; jpeg compressed bgr8'   # image_transport's format: web_video_server and rqt can decode it
        out_msg.data         = cv2.imencode('.jpg', output)[1].tobytes()
        self.pub_image.publish(out_msg)
        if self.pub_raw.get_subscription_count() > 0:
            raw = Image()
            raw.header = out_msg.header
            raw.height, raw.width = output.shape[:2]
            raw.encoding, raw.step = 'bgr8', output.shape[1] * 3
            raw.data = np.ascontiguousarray(output, dtype=np.uint8).tobytes()
            self.pub_raw.publish(raw)
        lane_msg      = Float32()
        lane_msg.data = float(np.clip(offset, -1.0, 1.0))
        self.pub_lane.publish(lane_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ${className}()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C or SIGTERM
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

export function generateObstacleDetectorCode(d) {
  if (!d) return "";

  const qcar = Boolean(d?.isQCarMode);
  const {
    nodeName      = "obstacle_detector",
    scanTopic     = "/scan",
    sector        = "front",
    threshold     = 0.5,
    outputTopic   = "/obstacle/distance",
    detectedTopic = "/obstacle/detected",
    // Scan angle (deg) that points at the car's front. The physical QCar 2's lidar frame
    // is mounted turned around (Quanser's fixed_lidar_frame: base_link→base_scan yaw −π),
    // so its front is at 180°; the browser sim's /scan has the front at 0°.
    frontAngleDeg = qcar ? 180 : 0,
    halfWidthDeg  = null,          // sector half-width; null = the sector's default
    minRange      = 0.08,          // m: closer returns are the car itself
    canvasId,
  } = d;

  const sec = SECTOR_DEGS[sector] || SECTOR_DEGS.front;
  const centreDeg = sec.centreDeg;
  const halfDeg = Number.isFinite(parseFloat(halfWidthDeg)) ? parseFloat(halfWidthDeg) : sec.halfDeg;
  const minDeg = centreDeg - halfDeg;
  const maxDeg = centreDeg + halfDeg;

  // Match the simulator's workspace namespace so /scan comes from the in-sim
  // LIDAR and the detection flags reach the rest of the pipeline.
  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const nsScan     = enforceWorkspace(scanTopic, ctx);
  const nsOutput   = enforceWorkspace(outputTopic, ctx);
  const nsDetected = enforceWorkspace(detectedTopic, ctx);

  const className = pascalCase(nodeName);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Obstacle Detector Node
# Scan input  : ${scanTopic}  (sensor_msgs/LaserScan)
# Sector      : ${sector}  (${minDeg}° .. ${maxDeg}° from the car's front, CCW)
# Front       : scan angle ${frontAngleDeg}° (QCar 2: 180°, its lidar is mounted turned around)
# Threshold   : ${threshold} m
# Distance out: ${outputTopic}  (Float32)
# Detected out: ${detectedTopic}  (Bool)
# =============================================================================

import math
import rclpy
from rclpy.node import Node
${LIVE_PARAMS_IMPORT_PY}
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Bool


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('scan_topic',     '${nsScan}')
        self.declare_parameter('output_topic',   '${nsOutput}')
        self.declare_parameter('detected_topic', '${nsDetected}')
        self.declare_parameter('threshold',      ${pyFloat(threshold, 0.5)})
        self.declare_parameter('front_angle_deg', ${pyFloat(frontAngleDeg, 0)})   # scan angle of the car's front
        self.declare_parameter('sector_centre_deg', ${pyFloat(centreDeg, 0)})   # from the front, CCW
        self.declare_parameter('sector_half_deg', ${pyFloat(halfDeg, 30)})
        self.declare_parameter('min_range',      ${pyFloat(minRange, 0.08)})    # m: ignore the car itself

        scan_topic     = self.get_parameter('scan_topic').value
        output_topic   = self.get_parameter('output_topic').value
        detected_topic = self.get_parameter('detected_topic').value
        self._threshold = self.get_parameter('threshold').value
        self._front = float(self.get_parameter('front_angle_deg').value)
        self._centre = float(self.get_parameter('sector_centre_deg').value)
        self._half = float(self.get_parameter('sector_half_deg').value)
        self._min_range = float(self.get_parameter('min_range').value)
${liveParamsInitPy({
    threshold:         ["'_threshold'", "float"],
    front_angle_deg:   ["'_front'", "float"],
    sector_centre_deg: ["'_centre'", "float"],
    sector_half_deg:   ["'_half'", "lambda v: min(180.0, abs(float(v)))"],
    min_range:         ["'_min_range'", "float"],
  })}

        self._pub_dist     = self.create_publisher(Float32, output_topic,   10)
        self._pub_detected = self.create_publisher(Bool,    detected_topic, 10)

        self._sub = self.create_subscription(
            LaserScan, scan_topic, self._scan_cb, 10)

        self.get_logger().info(
            f'Obstacle Detector ready — scan: {scan_topic}'
            f' | sector: {self._centre:.0f} ± {self._half:.0f}° from the front (scan {self._front:.0f}°)'
            f' | threshold: {self._threshold} m'
        )

    def _scan_cb(self, msg):
        angle_min = msg.angle_min
        angle_inc = msg.angle_increment
        ranges    = msg.ranges
        r_min     = msg.range_min
        r_max     = msg.range_max

        centre = math.radians(self._front + self._centre)
        half = math.radians(self._half)
        lo = max(r_min, self._min_range)

        valid_ranges = []
        for i, r in enumerate(ranges):
            angle = angle_min + i * angle_inc
            # Angle from the sector's centre, wrapped to [-pi, pi): scans may run 0..2pi.
            off = math.atan2(math.sin(angle - centre), math.cos(angle - centre))
            if abs(off) <= half and math.isfinite(r) and lo <= r <= r_max:
                valid_ranges.append(r)

        if valid_ranges:
            min_dist = min(valid_ranges)
        else:
            min_dist = float('inf')

        detected = min_dist < self._threshold

        dist_msg = Float32()
        dist_msg.data = float(min_dist) if math.isfinite(min_dist) else self._threshold * 10.0
        self._pub_dist.publish(dist_msg)

        det_msg = Bool()
        det_msg.data = bool(detected)
        self._pub_detected.publish(det_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ${className}()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
