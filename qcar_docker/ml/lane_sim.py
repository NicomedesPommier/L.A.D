"""The QCar front camera, modelled offline: what it sees from any pose + the true lane.

The browser sim's front CSI camera (sim/FrontCamera.jsx, sim/QCarCameras.jsx) is a
level pinhole: 320x240, 70 deg vertical FOV, 0.086 m above the ground and 0.18 m ahead
of the car's centre. The ground is a plane, so a homography takes the SDCS floor image
to the camera, and the Lanelet2 map projected the same way gives a perfect label.

Used by make_lane_dataset.py (training data) and the lane-detection tests.
Frames: map frame (x = sim_x, y = -sim_z). Run where lanelet2 + cv2 exist (ROS image).
"""
import math

import cv2
import numpy as np

W, H = 320, 240
FOV_V_DEG = 70.0
CAM_HEIGHT = 0.086
CAM_FORWARD = 0.18
F = (H / 2) / math.tan(math.radians(FOV_V_DEG) / 2)
FLOOR_M = (2400 * 0.002035, 3049 * 0.002035)   # the real SDCS mat, see sdcs_to_lanelet2.py


def ground_to_image(x, y, yaw, height=CAM_HEIGHT, forward=CAM_FORWARD, pitch=0.0):
    """3x3 homography: ground point (x, y, 1) in the map frame -> image pixel."""
    cx, cy = x + forward * math.cos(yaw), y + forward * math.sin(yaw)
    fx, fy = math.cos(yaw), math.sin(yaw)      # camera forward on the ground
    rx, ry = math.sin(yaw), -math.cos(yaw)     # camera right on the ground
    depth0, right0 = -(fx * cx + fy * cy), -(rx * cx + ry * cy)
    cp, sp = math.cos(pitch), math.sin(pitch)  # pitch > 0 tilts the camera down
    # camera coordinates of a ground point: xc = right, yc = down, zc = depth
    Rt = np.array([[rx, ry, right0],
                   [-sp * fx, -sp * fy, cp * height - sp * depth0],
                   [cp * fx, cp * fy, cp * depth0 + sp * height]])
    K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1.0]])
    return K @ Rt


def floor_to_map(floor_shape):
    """3x3: floor-image pixel -> map frame (the mat is centred on the origin)."""
    fh, fw = floor_shape[:2]
    return np.array([[FLOOR_M[0] / fw, 0, -FLOOR_M[0] / 2],
                     [0, -FLOOR_M[1] / fh, FLOOR_M[1] / 2],
                     [0, 0, 1.0]])


def horizon_row(pitch=0.0):
    return int(math.ceil(H / 2 - F * math.tan(pitch))) + 1


def load_floor(path, ground=(70, 70, 70)):
    """Floor image over the sim's dark-grey ground (its corners are transparent)."""
    img = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise FileNotFoundError(path)
    if img.shape[2] == 4:
        a = img[..., 3:4].astype(np.float32) / 255.0
        img = (img[..., :3] * a + np.array(ground, np.float32) * (1 - a)).astype(np.uint8)
    return img


def render(floor, x, y, yaw, sky=(235, 206, 170), pitch=0.0):
    """BGR camera frame from pose (x, y, yaw)."""
    H_img = ground_to_image(x, y, yaw, pitch=pitch) @ floor_to_map(floor.shape)
    # Distant floor is minified a lot: blur the source a little to avoid aliasing.
    frame = cv2.warpPerspective(floor, H_img, (W, H), flags=cv2.INTER_AREA, borderMode=cv2.BORDER_CONSTANT,
                                borderValue=(70, 70, 70))
    frame[:horizon_row(pitch)] = sky
    return frame


def polygon_to_image(xy, x, y, yaw, near=0.03, pitch=0.0):
    """Project a ground polygon; clips it against the camera's near plane first."""
    fx, fy = math.cos(yaw), math.sin(yaw)
    cx, cy = x + CAM_FORWARD * fx, y + CAM_FORWARD * fy
    depth = (xy[:, 0] - cx) * fx + (xy[:, 1] - cy) * fy
    out = []
    for i in range(len(xy)):
        j = (i + 1) % len(xy)
        if depth[i] >= near:
            out.append(xy[i])
        if (depth[i] >= near) != (depth[j] >= near):
            t = (near - depth[i]) / (depth[j] - depth[i])
            out.append(xy[i] + t * (xy[j] - xy[i]))
    if len(out) < 3:
        return None
    pts = cv2.perspectiveTransform(np.float32(out)[None], ground_to_image(x, y, yaw, pitch=pitch))[0]
    return pts


def lanelet_polygon(ll):
    left = np.array([[p.x, p.y] for p in ll.leftBound])
    right = np.array([[p.x, p.y] for p in ll.rightBound])
    return np.vstack([left, right[::-1]])


def ego_lanelets(lmap, graph, rules, x, y, yaw, ahead=1.6):
    """The lanelet under the car + what can follow it within `ahead` metres."""
    from lad_maps.routing import centerline_xy
    best, best_d = None, 1e9
    for ll in lmap.laneletLayer:
        if not rules.canPass(ll):
            continue
        c = centerline_xy(ll)
        k = int(np.argmin(np.hypot(c[:, 0] - x, c[:, 1] - y)))
        k2 = min(k + 1, len(c) - 1)
        k1 = k2 - 1 if k2 > 0 else 0
        t = math.atan2(c[k2, 1] - c[k1, 1], c[k2, 0] - c[k1, 0])
        if math.cos(t - yaw) < 0.3:     # must run the way the car faces
            continue
        d = float(np.hypot(c[k, 0] - x, c[k, 1] - y))
        if d < best_d:
            best, best_d = ll, d
    if best is None:
        return []
    out, frontier, dist = [best], [best], 0.0
    while frontier and dist < ahead:
        nxt = []
        for ll in frontier:
            for s in graph.following(ll):
                if s.id not in {o.id for o in out}:
                    out.append(s)
                    nxt.append(s)
        frontier = nxt
        dist += 0.5
    return out


def lane_mask(lanelets, x, y, yaw, pitch=0.0):
    """uint8 mask (255 = the lane the car is in, and where it can continue)."""
    m = np.zeros((H, W), np.uint8)
    for ll in lanelets:
        pts = polygon_to_image(lanelet_polygon(ll), x, y, yaw, pitch=pitch)
        if pts is not None:
            cv2.fillPoly(m, [np.round(pts).astype(np.int32)], 255)   # one at a time: overlaps must stay filled
    m[:horizon_row(pitch)] = 0
    return m
