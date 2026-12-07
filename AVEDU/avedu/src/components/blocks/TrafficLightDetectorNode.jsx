import React from "react";
import makeSignalNode from "./components/SignalNode";

// Traffic Light Detector — camera → stop + speed limit for a follower
// (generator: ros2-helpers/traffic_light_detector.js).
export const TRAFFIC_LIGHT_FIELDS = [
  { key: "nodeName",        label: "Node name",                   def: "traffic_light_detector" },
  { key: "cameraTopic",     label: "Camera topic",                def: "/camera/csi_front/image/compressed" },
  { key: "stopTopic",       label: "Stop topic (Bool)",           def: "/traffic_light/stop" },
  { key: "speedLimitTopic", label: "Speed limit topic (Float32)", def: "/traffic_light/speed_limit" },
  { key: "stateTopic",      label: "State topic (String)",        def: "/traffic_light/state" },
  { key: "imageTopic",      label: "Debug image topic",           def: "/traffic_light/image" },
  { key: "roiBottom",       label: "Search top % of image",       def: 60, type: "number", step: "5" },
  { key: "minArea",         label: "Min lamp area (px)",          def: 40, type: "number", step: "10" },
  { key: "confirmFrames",   label: "Frames to confirm a change",  def: 3, type: "number", step: "1" },
  { key: "yellowSpeed",     label: "Speed on yellow (m/s)",       def: 0.2, type: "number", step: "0.05" },
];

export default makeSignalNode({
  type: "trafficLightDetector",
  title: <>&#128678; Traffic Light Detector</>,
  accent: "red",
  fields: TRAFFIC_LIGHT_FIELDS,
  outputs: [
    { id: "stop",       label: "stop",        color: "red",    title: "True on red → follower 'stop'" },
    { id: "speedLimit", label: "speed limit", color: "purple", title: "yellow → slow, red → 0, else none → follower 'speedLimit'" },
  ],
  hint: "Red → stop. Yellow → slow down. Green / nothing → no limit. Colour segmentation; classify() is where a trained model would go.",
  info: (v) => <>Subscribes <code>{v.cameraTopic}</code> &rarr; <code>{v.stopTopic}</code> · <code>{v.speedLimitTopic}</code></>,
});
