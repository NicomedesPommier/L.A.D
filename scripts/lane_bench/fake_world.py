"""Test harness for lane_drive's camera pipeline (run in a ROS 2 container).

Renders what the QCar's four CSI fisheye cameras would see of a lane on a dark
road, for a KNOWN car pose relative to that lane, and publishes them as
/camera/csi_*/compressed at 10 Hz. Also publishes the lane centre line as
/planned_path (map frame = lane frame) and a deliberately WRONG dead-reckoning
pose on /odom_raw, so the Lane Localizer can be checked to pull it back.

    python3 fake_world.py <offset_m> <heading_deg> [<odom_err_lat_m> <odom_err_yaw_deg>]
"""
import math
import os
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CompressedImage
from rclpy.qos import QoSProfile, DurabilityPolicy

LANE_W = 0.266
W, H = 820, 410
FX, FY, CX, CY = 318.86, 312.14, 401.34, 201.5
CAM_H = 0.093
POSES = {'front': (0.192, 0.0, 0), 'right': (0.129, -0.068, -90),
         'back': (-0.167, 0.0, 180), 'left': (0.128, 0.052, 90)}


def render(cam, off, head):
    px, py, yaw_deg = POSES[cam]
    yaw = math.radians(yaw_deg)
    zc = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    xc = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    yc = np.cross(zc, xc)
    u, v = np.meshgrid(np.arange(W) + 0.0, np.arange(H) + 0.0)
    xd, yd = (u - CX) / FX, (v - CY) / FY
    th = np.sqrt(xd * xd + yd * yd)                 # equidistant fisheye, k = 0
    s = np.where(th > 1e-9, np.sin(th) / np.maximum(th, 1e-9), 1.0)
    dc = np.stack([s * xd, s * yd, np.cos(th)])     # ray in the camera frame
    R = np.stack([xc, yc, zc], axis=1)              # camera -> car
    d = np.tensordot(R, dc, axes=1)
    ground = d[2] < -1e-6
    t = np.where(ground, CAM_H / np.maximum(-d[2], 1e-6), 0.0)
    X, Y = px + t * d[0], py + t * d[1]
    # car frame -> lane frame (car at lateral `off`, heading `head` relative to the lane)
    xl = X * math.cos(head) - Y * math.sin(head)
    yl = X * math.sin(head) + Y * math.cos(head) + off
    img = np.full((H, W, 3), 175, np.uint8)         # walls above the horizon
    rng = np.random.default_rng(0)
    road = np.clip(38 + rng.normal(0, 6, (H, W)), 0, 255).astype(np.uint8)
    for k in range(3):
        img[..., k] = np.where(ground, road, img[..., k])
    paint = 0.0125                                  # half of a 2.5 cm marking
    if os.environ.get('MAT') == 'lad':
        # LAD's real mat: dark GREY road, white solid edge lines, white dashed centre line,
        # white floor beside the road (FLOOR_GAP m of road past the edge line, 0 = touching),
        # and ceiling-light glare patches on the road.
        gap = float(os.environ.get('FLOOR_GAP', '0.03'))
        road_v = np.clip(float(os.environ.get('ROAD_V', '72')) + rng.normal(0, 7, (H, W)), 0, 255).astype(np.uint8)
        for k in range(3):
            img[..., k] = np.where(ground, road_v, img[..., k])
        floor = ground & ((yl < -LANE_W / 2 - gap) | (yl > 1.5 * LANE_W + gap))
        img[floor] = (222, 224, 226)
        for gx, gy, ra, rb in ((0.35, 0.05, 0.07, 0.04), (-0.45, -0.02, 0.06, 0.05), (0.75, 0.2, 0.09, 0.05),
                               (-0.2, 0.33, 0.05, 0.04), (0.15, -0.09, 0.05, 0.03)):
            glare = ground & (((xl - gx) / ra) ** 2 + ((yl - gy) / rb) ** 2 < 1.0)
            img[glare] = (232, 230, 236)
        white = ground & ((np.abs(yl + LANE_W / 2) < paint) | (np.abs(yl - 1.5 * LANE_W) < paint))
        centre = ground & (np.abs(yl - LANE_W / 2) < paint) & ((xl % 0.3) < 0.18)
        img[white] = (240, 240, 240)
        # LAD's real mat has a YELLOW dashed centre line (YELLOW_CENTRE=0: white like before)
        img[centre] = (40, 200, 225) if os.environ.get('YELLOW_CENTRE', '1') == '1' else (240, 240, 240)
    elif os.environ.get('MAT') == 'sdcs':
        # SDCS mat: solid yellow centre line, NO white edge lines - beige kerbs where the road ends
        yellow = ground & (np.abs(yl - LANE_W / 2) < paint)
        kerb = ground & ((yl < -LANE_W / 2) | (yl > 1.5 * LANE_W))
        img[kerb] = (170, 185, 200)
        img[yellow] = (30, 200, 230)
    else:
        yellow = ground & (np.abs(yl - LANE_W / 2) < paint) & ((xl % 0.3) < 0.18)    # dashed centre line
        white = ground & ((np.abs(yl + LANE_W / 2) < paint) | (np.abs(yl - 1.5 * LANE_W) < paint))
        img[yellow] = (30, 200, 230)
        img[white] = (235, 235, 235)
    if os.environ.get('TINT') == '1':
        # The QCar's CSI cast measured 2026-11-24 (white floor B 160 G 148 R 175): divide by
        # the grey-world gains (B 1.005, G 1.089, R 0.92) -> pink/magenta like the real camera.
        img = np.clip(img.astype(np.float32) / np.array([1.005, 1.089, 0.92], np.float32), 0, 255).astype(np.uint8)
    return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()


class FakeWorld(Node):
    def __init__(self, off, head_deg, err_lat, err_yaw_deg):
        super().__init__('fake_world')
        head = math.radians(head_deg)
        self.jpgs = {c: render(c, off, head) for c in POSES}
        for c, j in self.jpgs.items():
            open(f'/tmp/fake_{c}.jpg', 'wb').write(j)
        self.pubs = {c: self.create_publisher(CompressedImage, f'/camera/csi_{c}/compressed', 2) for c in POSES}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, '/planned_path', latched)
        self.odom_pub = self.create_publisher(Odometry, '/odom_raw', 10)
        path = Path()
        path.header.frame_id = 'map'
        for i in range(81):                          # lane centre line y = 0, x from -2 to 2
            ps = PoseStamped()
            ps.pose.position.x = -2.0 + 0.05 * i
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)
        # the car's TRUE pose in the map is (0.5, off, head); odometry reports it wrong
        self.raw = (0.5, off + err_lat, head + math.radians(err_yaw_deg))
        self.create_timer(0.1, self.tick)
        self.create_timer(0.02, self.odom)
        self.get_logger().info(f'true pose: offset {off:+.3f} m, heading {head_deg:+.1f} deg; '
                               f'odometry error {err_lat:+.3f} m, {err_yaw_deg:+.1f} deg')

    def tick(self):
        now = self.get_clock().now().to_msg()
        for c, p in self.pubs.items():
            m = CompressedImage()
            m.header.stamp = now
            m.format = 'bgr8; jpeg compressed bgr8'
            m.data = self.jpgs[c]
            p.publish(m)

    def odom(self):
        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id, o.child_frame_id = 'map', 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = self.raw[0], self.raw[1]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.raw[2] / 2), math.cos(self.raw[2] / 2)
        self.odom_pub.publish(o)


def main():
    a = [float(x) for x in sys.argv[1:]] + [0.0] * 4
    rclpy.init()
    n = FakeWorld(a[0], a[1], a[2], a[3])
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
