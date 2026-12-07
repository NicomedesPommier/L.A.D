// TF Frame / Child Frame blocks → a TF broadcaster node (one block = one node).
//
// Wire the frame's output into Convert to Code. The parent frame is whatever is
// wired into the block's "parent" handle: a World Frame block (its Frame ID, e.g.
// "world" or the robot's "base_link"), or another TF Frame / Child Frame.
//
// - static (default): sent once on /tf_static (latched) with tf2's
//   StaticTransformBroadcaster, and sent again whenever a pose parameter changes.
// - dynamic: re-sent on /tf at rate_hz.
// The pose (x, y, z, roll, pitch, yaw) is live: `ros2 param set` or the simulator's
// ROS Params widget moves the frame while the node runs.
//
// The quaternion is computed here: tf_transformations is not installed in the
// LAD containers. /tf and /tf_static belong to the whole ROS graph (they are not
// per workspace), so frame names must be unique among the people sharing it.

import { pascalCase, pyFloat, LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy } from "./utils";

const cleanFrame = (s) => String(s ?? "").trim().replace(/^\/+/, "");
const pyStr = (s) => `'${String(s).replace(/\\/g, "\\\\").replace(/'/g, "\\'")}'`;

/** The frame a TF block defines (TF Frame: frameId, Child Frame: childFrameId). */
export function tfFrameName(d) {
  return cleanFrame(d?.childFrameId || d?.frameId);
}

/** Parent frame of a TF block: the block wired into its "parent" handle ("world" when nothing is). */
export function resolveTfParent(nodeId, nodes = [], edges = []) {
  const edge = edges.find((e) => e.target === nodeId && e.targetHandle === "parent_frame");
  const parent = edge && nodes.find((n) => n.id === edge.source);
  if (!parent) return "world";
  if (parent.type === "tfWorld") return cleanFrame(parent.data?.frameId) || "world";
  return tfFrameName(parent.data) || "world";
}

export function generateTfBroadcasterCode(d, parentFrameId = "world") {
  if (!d) return "";
  const child = tfFrameName(d);
  if (!child) return "# Give this frame a name (Frame ID) first";
  const parent = cleanFrame(parentFrameId) || "world";
  if (parent === child) return `# A frame cannot be its own parent ('${child}')`;

  const p = d.position || {};
  const r = d.rotation || {};
  const isStatic = (d.broadcastType || "static") !== "dynamic";
  const nodeName = `${child.replace(/[^A-Za-z0-9_]/g, "_")}_tf`;
  const className = `${pascalCase(nodeName)}Broadcaster`;
  const pose = ["x", "y", "z", "roll", "pitch", "yaw"];

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# TF broadcaster:  ${parent}  →  ${child}
#   ${isStatic ? "static  — sent once on /tf_static (latched), and again when the pose changes" : "dynamic — re-sent on /tf at rate_hz"}
#   Pose of ${child} seen from ${parent}: x y z (m), roll pitch yaw (rad).
#   The pose parameters are live:  ros2 param set /${nodeName} z 0.12
# Check it:  ros2 run tf2_ros tf2_echo ${parent} ${child}
# =============================================================================

import math

import rclpy
from rclpy.node import Node
${LIVE_PARAMS_IMPORT_PY}
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


${LIVE_PARAMS_HELPER_PY}


def quaternion_from_rpy(roll, pitch, yaw):
    """Fixed-axis roll (x), pitch (y), yaw (z) -> quaternion (x, y, z, w), as in URDF."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')
        self.declare_parameter('parent_frame', ${pyStr(parent)})
        self.declare_parameter('child_frame', ${pyStr(child)})
        self.declare_parameter('x', ${pyFloat(p.x)})
        self.declare_parameter('y', ${pyFloat(p.y)})
        self.declare_parameter('z', ${pyFloat(p.z)})
        self.declare_parameter('roll', ${pyFloat(r.roll)})
        self.declare_parameter('pitch', ${pyFloat(r.pitch)})
        self.declare_parameter('yaw', ${pyFloat(r.yaw)})
        self.declare_parameter('static', ${isStatic ? "True" : "False"})   # False: re-sent on /tf at rate_hz
        self.declare_parameter('rate_hz', 10.0)
        gp = lambda n: self.get_parameter(n).value
        self.parent_frame = str(gp('parent_frame')).lstrip('/')
        self.child_frame = str(gp('child_frame')).lstrip('/')
        self.pose = {k: float(gp(k)) for k in (${pose.map((k) => `'${k}'`).join(", ")})}
        self.static = bool(gp('static'))
        self.broadcaster = StaticTransformBroadcaster(self) if self.static else TransformBroadcaster(self)
${liveParamsInitPy(Object.fromEntries(pose.map((k) => [k, [`lambda v: self._move('${k}', v)`, "float"]])))}
        self.send()
        if not self.static:
            self.create_timer(1.0 / max(0.1, float(gp('rate_hz'))), self.send)
        self.get_logger().info(
            f"TF {self.parent_frame} -> {self.child_frame} ({'static' if self.static else 'dynamic'})")

    def _move(self, key, value):
        self.pose[key] = float(value)
        self.send()

    def send(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.parent_frame
        t.child_frame_id = self.child_frame
        t.transform.translation.x = self.pose['x']
        t.transform.translation.y = self.pose['y']
        t.transform.translation.z = self.pose['z']
        qx, qy, qz, qw = quaternion_from_rpy(self.pose['roll'], self.pose['pitch'], self.pose['yaw'])
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = ${className}()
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
`;
}
