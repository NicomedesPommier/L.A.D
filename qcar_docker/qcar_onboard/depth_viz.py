#!/usr/bin/env python3
"""
depth_viz — the RealSense depth image (/camera/depth_image, mono16 in mm) as a
colour image (/camera/depth_viz, bgr8) that web_video_server can stream.

Streaming mono16 directly just divides by 256, so 0–5 m comes out almost
black. Here: near = red … far = blue (0.1–3 m, set with max_range_m), black =
no reading. Only subscribes to the raw depth while someone watches depth_viz,
so idle it costs nothing.
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class DepthViz(Node):
    def __init__(self):
        super().__init__('depth_viz')
        self.declare_parameter('in_topic', '/camera/depth_image')
        self.declare_parameter('out_topic', '/camera/depth_viz')
        self.declare_parameter('max_range_m', 3.0)
        self.declare_parameter('max_rate_hz', 15.0)
        self._bridge = CvBridge()
        self._pub = self.create_publisher(Image, self.get_parameter('out_topic').value, 1)
        self._sub = None
        self._last = 0.0
        self.create_timer(1.0, self._watch)

    def _watch(self):
        watching = self._pub.get_subscription_count() > 0
        if watching and self._sub is None:
            self._sub = self.create_subscription(Image, self.get_parameter('in_topic').value,
                                                 self._cb, qos_profile_sensor_data)
        elif not watching and self._sub is not None:
            self.destroy_subscription(self._sub)
            self._sub = None

    def _cb(self, msg):
        # Quanser's rgbd node publishes an empty (0x0) image whenever no new
        # frame is ready; skip those rather than crash.
        if msg.width == 0 or msg.height == 0 or not msg.data:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._last < 1.0 / float(self.get_parameter('max_rate_hz').value):
            return
        self._last = now
        depth = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough').astype(np.float32)
        far = float(self.get_parameter('max_range_m').value) * 1000.0
        scaled = np.clip((depth - 100.0) / (far - 100.0), 0.0, 1.0)
        img = cv2.applyColorMap((255 - scaled * 255).astype(np.uint8), cv2.COLORMAP_JET)
        img[depth == 0] = 0
        out = self._bridge.cv2_to_imgmsg(img, encoding='bgr8')
        out.header = msg.header
        self._pub.publish(out)


def main():
    rclpy.init()
    node = DepthViz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
