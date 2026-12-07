// =============================================================================
// pedestrian_detector.js
// Generator for the `pedestrianDetector` RosFlow node (one ROS 2 code → one
// file).
//
// Camera → people with OpenCV's built-in HOG + linear SVM person detector (a
// classic machine-learning model that ships with OpenCV, no download needed).
// How close a person is comes from the box height relative to the image:
//   box ≥ stop_ratio of the image  → stop        (Bool True, held hold_time s)
//   any person detected            → speed_limit = slow_speed m/s
//   nobody                         → speed_limit = −1 (no limit)
// Outputs plug into a follower's `stop` and `speedLimit` inputs. Detection runs
// at detect_hz on the latest frame (HOG is heavy). `detect()` is the single
// place to swap in a deep model (e.g. YOLO) — keep it returning
// [(x, y, w, h, score), ...].
// =============================================================================

import {
  pascalCase, enforceWorkspace,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

export function generatePedestrianDetectorCode(d) {
  if (!d) return "";

  const {
    nodeName        = "pedestrian_detector",
    cameraTopic     = "/camera/csi_front/image/compressed",
    stopTopic       = "/pedestrian/stop",
    speedLimitTopic = "/pedestrian/speed_limit",
    imageTopic      = "/pedestrian/image",
    stopRatio       = 0.5,
    slowSpeed       = 0.15,
    scoreThreshold  = 0.5,
    detectHz        = 5,
    holdTime        = 1.0,
    canvasId,
  } = d;

  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const nsCam   = enforceWorkspace(cameraTopic, ctx);
  const nsStop  = enforceWorkspace(stopTopic, ctx);
  const nsLimit = enforceWorkspace(speedLimitTopic, ctx);
  const nsImage = enforceWorkspace(imageTopic, ctx).replace(/\/compressed$/, "") + "/compressed";
  const compressed = nsCam.endsWith("/compressed");
  const className = pascalCase(nodeName);
  const num = (v, def) => (Number.isFinite(parseFloat(v)) ? parseFloat(v) : def).toFixed(3);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Pedestrian Detector (OpenCV HOG + SVM people detector)
# Camera in : ${cameraTopic}
# Stop out  : ${stopTopic}  (Bool, person closer than stop_ratio)
# Limit out : ${speedLimitTopic}  (Float32 m/s: person seen → slow_speed, else -1)
# Image out : ${imageTopic}  (annotated CompressedImage)
# =============================================================================

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
${LIVE_PARAMS_IMPORT_PY}
from sensor_msgs.msg import ${compressed ? "CompressedImage" : "Image, CompressedImage"}${compressed ? "" : "\nfrom cv_bridge import CvBridge"}
from std_msgs.msg import Bool, Float32


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('camera_topic',      '${nsCam}')
        self.declare_parameter('stop_topic',        '${nsStop}')
        self.declare_parameter('speed_limit_topic', '${nsLimit}')
        self.declare_parameter('image_topic',       '${nsImage}')
        self.declare_parameter('stop_ratio',        ${num(stopRatio, 0.5)})    # box height / image height
        self.declare_parameter('slow_speed',        ${num(slowSpeed, 0.15)})   # m/s while a person is seen
        self.declare_parameter('score_threshold',   ${num(scoreThreshold, 0.5)})
        self.declare_parameter('detect_hz',         ${num(detectHz, 5)})
        self.declare_parameter('hold_time',         ${num(holdTime, 1.0)})     # s to keep stopping

        gp = lambda n: self.get_parameter(n).value
        self._stop_ratio = float(gp('stop_ratio'))
        self._slow_speed = float(gp('slow_speed'))
        self._score = float(gp('score_threshold'))
        self._hold = float(gp('hold_time'))
${liveParamsInitPy({
    stop_ratio:      ["'_stop_ratio'", "float"],
    slow_speed:      ["'_slow_speed'", "float"],
    score_threshold: ["'_score'", "float"],
    hold_time:       ["'_hold'", "float"],
  })}

        # The HOG people detector ships with OpenCV 4.x (ROS Humble has 4.5);
        # OpenCV 5 moved it to opencv-contrib.
        if hasattr(cv2, 'HOGDescriptor'):
            self._hog = cv2.HOGDescriptor()
            self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        else:
            self._hog = None
            self.get_logger().error(
                f'OpenCV {cv2.__version__} has no HOGDescriptor — install OpenCV 4.x '
                'or replace detect() with another model. No people will be detected.')
        self._frame = None
        self._last_close = None
${compressed ? "" : "        self._bridge = CvBridge()\n"}
        self._pub_stop  = self.create_publisher(Bool,    gp('stop_topic'), 10)
        self._pub_limit = self.create_publisher(Float32, gp('speed_limit_topic'), 10)
        self._pub_image = self.create_publisher(CompressedImage, gp('image_topic'), 10)
        self.create_subscription(${compressed ? "CompressedImage" : "Image"}, gp('camera_topic'), self._image_cb, 10)
        self.create_timer(1.0 / max(float(gp('detect_hz')), 0.5), self._detect_tick)

        self.get_logger().info(f'Pedestrian detector ready — camera: {gp("camera_topic")}')

    def _image_cb(self, msg):
        self._frame = msg   # decode lazily, only the frames we actually process

    def detect(self, frame):
        """Return [(x, y, w, h, score), ...] in frame pixels."""
        if self._hog is None:
            return []
        scale = 320.0 / frame.shape[1] if frame.shape[1] > 320 else 1.0
        small = cv2.resize(frame, None, fx=scale, fy=scale) if scale != 1.0 else frame
        rects, weights = self._hog.detectMultiScale(small, winStride=(8, 8), padding=(8, 8), scale=1.05)
        out = []
        for (x, y, w, h), s in zip(rects, np.ravel(weights) if len(weights) else []):
            if float(s) >= self._score:
                out.append((int(x / scale), int(y / scale), int(w / scale), int(h / scale), float(s)))
        return out

    def _detect_tick(self):
        if self._frame is None:
            return
        msg, self._frame = self._frame, None
${compressed
  ? "        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)"
  : "        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')"}
        if frame is None:
            return

        people = self.detect(frame)
        now = self.get_clock().now().nanoseconds * 1e-9
        closest = max((h / frame.shape[0] for _, _, _, h, _ in people), default=0.0)
        if closest >= self._stop_ratio:
            self._last_close = now
        stop_now = self._last_close is not None and now - self._last_close <= self._hold

        stop = Bool()
        stop.data = bool(stop_now)
        self._pub_stop.publish(stop)

        limit = Float32()
        limit.data = 0.0 if stop_now else (self._slow_speed if people else -1.0)
        self._pub_limit.publish(limit)

        for x, y, w, h, s in people:
            color = (0, 0, 255) if h / frame.shape[0] >= self._stop_ratio else (0, 200, 255)
            cv2.rectangle(frame, (x, y), (x + w, y + h), color, 2)
            cv2.putText(frame, f'{s:.2f}', (x, max(15, y - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
        label = 'STOP' if stop_now else (f'slow ({len(people)})' if people else 'clear')
        cv2.putText(frame, f'pedestrian: {label}', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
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
