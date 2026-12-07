import React from "react";
import makeSignalNode from "./components/SignalNode";

// Pedestrian Detector — camera → stop + speed limit for a follower
// (generator: ros2-helpers/pedestrian_detector.js).
export const PEDESTRIAN_FIELDS = [
  { key: "nodeName",        label: "Node name",                    def: "pedestrian_detector" },
  { key: "cameraTopic",     label: "Camera topic",                 def: "/camera/csi_front/image/compressed" },
  { key: "stopTopic",       label: "Stop topic (Bool)",            def: "/pedestrian/stop" },
  { key: "speedLimitTopic", label: "Speed limit topic (Float32)",  def: "/pedestrian/speed_limit" },
  { key: "imageTopic",      label: "Debug image topic",            def: "/pedestrian/image" },
  { key: "stopRatio",       label: "Stop when box ≥ (× image height)", def: 0.5, type: "number", step: "0.05" },
  { key: "slowSpeed",       label: "Speed while a person is seen (m/s)", def: 0.15, type: "number", step: "0.05" },
  { key: "scoreThreshold",  label: "Detection score threshold",    def: 0.5, type: "number", step: "0.1" },
  { key: "detectHz",        label: "Detection rate (Hz)",          def: 5, type: "number", step: "1" },
  { key: "holdTime",        label: "Keep stopping for (s)",        def: 1.0, type: "number", step: "0.5" },
];

export default makeSignalNode({
  type: "pedestrianDetector",
  title: <>&#128694; Pedestrian Detector</>,
  accent: "red",
  fields: PEDESTRIAN_FIELDS,
  outputs: [
    { id: "stop",       label: "stop",        color: "red",    title: "Person close → follower 'stop'" },
    { id: "speedLimit", label: "speed limit", color: "purple", title: "Person seen → slow → follower 'speedLimit'" },
  ],
  hint: "OpenCV HOG + SVM people detector. Close person → stop, any person → slow. detect() is where a YOLO model would go.",
  info: (v) => <>Subscribes <code>{v.cameraTopic}</code> &rarr; <code>{v.stopTopic}</code> · <code>{v.speedLimitTopic}</code></>,
});
