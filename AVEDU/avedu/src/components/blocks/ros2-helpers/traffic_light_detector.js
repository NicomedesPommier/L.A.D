// =============================================================================
// traffic_light_detector.js
// Generator for the `trafficLightDetector` RosFlow node (one ROS 2 code → one
// file).
//
// Camera → traffic-light state with OpenCV colour segmentation (lit, saturated,
// roughly round blobs in the upper part of the image). The state must hold for
// `confirm_frames` frames before it is acted on. Outputs plug into a follower:
//   stop        (Bool)    True on RED                → follower `stop` input
//   speed_limit (Float32) YELLOW → yellow_speed m/s,
//                         RED → 0, else −1 (no limit) → follower `speedLimit`
//   state       (String)  red / yellow / green / none
//   image       (CompressedImage) annotated debug view
// `classify()` is the single place to swap in a learned model (e.g. YOLO).
// =============================================================================

import {
  pascalCase, enforceWorkspace,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

export function generateTrafficLightDetectorCode(d) {
  if (!d) return "";

  const {
    nodeName        = "traffic_light_detector",
    cameraTopic     = "/camera/csi_front/image/compressed",
    stopTopic       = "/traffic_light/stop",
    speedLimitTopic = "/traffic_light/speed_limit",
    stateTopic      = "/traffic_light/state",
    imageTopic      = "/traffic_light/image",
    roiBottom       = 60,
    minArea         = 40,
    confirmFrames   = 3,
    yellowSpeed     = 0.2,
    canvasId,
  } = d;

  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const nsCam   = enforceWorkspace(cameraTopic, ctx);
  const nsStop  = enforceWorkspace(stopTopic, ctx);
  const nsLimit = enforceWorkspace(speedLimitTopic, ctx);
  const nsState = enforceWorkspace(stateTopic, ctx);
  const nsImage = enforceWorkspace(imageTopic, ctx).replace(/\/compressed$/, "") + "/compressed";
  const compressed = nsCam.endsWith("/compressed");
  const className = pascalCase(nodeName);
  const num = (v, def) => (Number.isFinite(parseFloat(v)) ? parseFloat(v) : def);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Traffic Light Detector (OpenCV colour segmentation)
# Camera in   : ${cameraTopic}
# Stop out    : ${stopTopic}  (Bool, True on RED)
# Limit out   : ${speedLimitTopic}  (Float32 m/s: yellow → ${num(yellowSpeed, 0.2)}, red → 0, else -1)
# State out   : ${stateTopic}  (String)
# Image out   : ${imageTopic}  (annotated CompressedImage)
# =============================================================================

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
${LIVE_PARAMS_IMPORT_PY}
from sensor_msgs.msg import ${compressed ? "CompressedImage" : "Image, CompressedImage"}${compressed ? "" : "\nfrom cv_bridge import CvBridge"}
from std_msgs.msg import Bool, Float32, String

# HSV ranges of LIT lamps (high saturation + value). Red wraps around hue 0.
COLOR_RANGES = {
    'red':    [((0, 120, 150), (10, 255, 255)), ((170, 120, 150), (180, 255, 255))],
    'yellow': [((18, 120, 150), (35, 255, 255))],
    'green':  [((45, 100, 150), (90, 255, 255))],
}
DRAW = {'red': (0, 0, 255), 'yellow': (0, 220, 255), 'green': (0, 200, 0)}


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('camera_topic',      '${nsCam}')
        self.declare_parameter('stop_topic',        '${nsStop}')
        self.declare_parameter('speed_limit_topic', '${nsLimit}')
        self.declare_parameter('state_topic',       '${nsState}')
        self.declare_parameter('image_topic',       '${nsImage}')
        self.declare_parameter('roi_bottom_percent', ${num(roiBottom, 60)})   # search the top N% of the image
        self.declare_parameter('min_area',          ${num(minArea, 40)})      # px
        self.declare_parameter('confirm_frames',    ${Math.max(1, parseInt(confirmFrames, 10) || 3)})
        self.declare_parameter('yellow_speed',      ${num(yellowSpeed, 0.2).toFixed(3)})   # m/s

        gp = lambda n: self.get_parameter(n).value
        self._roi = float(gp('roi_bottom_percent')) / 100.0
        self._min_area = float(gp('min_area'))
        self._confirm = int(gp('confirm_frames'))
        self._yellow_speed = float(gp('yellow_speed'))
${liveParamsInitPy({
    roi_bottom_percent: ["'_roi'", "lambda v: float(v) / 100.0"],
    min_area:           ["'_min_area'", "float"],
    confirm_frames:     ["'_confirm'", "lambda v: max(1, int(v))"],
    yellow_speed:       ["'_yellow_speed'", "float"],
  })}

        self._candidate, self._count = 'none', 0
        self._state = 'none'
${compressed ? "" : "        self._bridge = CvBridge()\n"}
        self._pub_stop  = self.create_publisher(Bool,    gp('stop_topic'), 10)
        self._pub_limit = self.create_publisher(Float32, gp('speed_limit_topic'), 10)
        self._pub_state = self.create_publisher(String,  gp('state_topic'), 10)
        self._pub_image = self.create_publisher(CompressedImage, gp('image_topic'), 10)
        self.create_subscription(${compressed ? "CompressedImage" : "Image"}, gp('camera_topic'), self._image_cb, 10)

        self.get_logger().info(f'Traffic light detector ready — camera: {gp("camera_topic")}')

    def classify(self, frame):
        """Return (state, boxes). Swap this for a learned detector if you like."""
        h = frame.shape[0]
        roi = frame[: max(1, int(h * self._roi)), :]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        best, best_area, boxes = 'none', 0.0, []
        for color, ranges in COLOR_RANGES.items():
            mask = np.zeros(hsv.shape[:2], np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = cv2.contourArea(cnt)
                x, y, w, hh = cv2.boundingRect(cnt)
                round_enough = 0.5 <= w / max(hh, 1) <= 2.0
                if area >= self._min_area and round_enough:
                    boxes.append((color, x, y, w, hh))
                    if area > best_area:
                        best, best_area = color, area
        return best, boxes

    def _image_cb(self, msg):
${compressed
  ? "        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)"
  : "        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')"}
        if frame is None:
            return
        raw, boxes = self.classify(frame)

        # Debounce: a new state must hold for confirm_frames frames.
        if raw == self._candidate:
            self._count += 1
        else:
            self._candidate, self._count = raw, 1
        if self._count >= self._confirm:
            self._state = self._candidate

        stop = Bool()
        stop.data = self._state == 'red'
        self._pub_stop.publish(stop)

        limit = Float32()
        limit.data = {'red': 0.0, 'yellow': self._yellow_speed}.get(self._state, -1.0)
        self._pub_limit.publish(limit)

        state = String()
        state.data = self._state
        self._pub_state.publish(state)

        for color, x, y, w, hh in boxes:
            cv2.rectangle(frame, (x, y), (x + w, y + hh), DRAW[color], 2)
        cv2.putText(frame, f'light: {self._state}', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, DRAW.get(self._state, (255, 255, 255)), 2)
        out = CompressedImage()
        out.header.stamp = self.get_clock().now().to_msg()
        out.format = 'bgr8; jpeg compressed bgr8'   # image_transport's format: web_video_server and rqt can decode it
        out.data = cv2.imencode('.jpg', frame)[1].tobytes()
        self._pub_image.publish(out)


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
