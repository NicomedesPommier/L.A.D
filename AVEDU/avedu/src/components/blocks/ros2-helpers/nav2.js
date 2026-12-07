// =============================================================================
// nav2.js
// Generator for the `nav2NavigateToPose` RosFlow node (one ROS 2 code → one file).
//
// Emits a real rclpy ActionClient for nav2_msgs/action/NavigateToPose — the
// standard Nav2 "go to this pose" interface. It waits for the /navigate_to_pose
// action server, sends the goal (from a connected Nav2 Goal block, or the
// node's own fallback fields), streams feedback (distance remaining), and
// reports the result.
//
// Runtime contract: the server side is the full Nav2 stack brought up by
//   ros2 launch qcar_bringup nav2_browser_sim.launch.py sim_ns:=/ws_<id>
// which also runs nav2_sim_bridge (TF + re-stamped /odom + /scan). The goal is
// expressed in the "map" frame, which for the browser sim equals world
// coordinates (world_x = sim_x, world_y = -sim_z). The action itself is NOT
// workspace-namespaced — Nav2 runs in the root namespace — so the client always
// talks to /navigate_to_pose regardless of the sim's /ws_<id> topic namespace.
// =============================================================================

import { pascalCase } from "./utils";

const num = (v, d) => {
  const n = Number.parseFloat(v);
  return Number.isFinite(n) ? n : d;
};

export function generateNav2NavigateToPoseCode(d) {
  if (!d) return "";

  const nodeName = d.navigatorName || "nav2_navigate_to_pose_client";
  const actionName = d.actionName || "/navigate_to_pose";

  // Goal comes from a connected Nav2 Goal block (persisted onto d.goal) or the
  // block's own default. Shape: goal.pose.pose.{position,orientation}.
  const pose = d?.goal?.pose?.pose || {};
  const pos = pose.position || {};
  const ori = pose.orientation || {};
  const frameId = d?.goal?.pose?.header?.frame_id || "map";

  const gx = num(pos.x, 0.0);
  const gy = num(pos.y, 0.0);
  // Default yaw derived from the goal quaternion (z, w) if present.
  const qz = num(ori.z, 0.0);
  const qw = num(ori.w, 1.0);
  const gyaw = 2.0 * Math.atan2(qz, qw);

  const className = pascalCase(nodeName);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Nav2 NavigateToPose action client
#   Action: ${actionName}   (nav2_msgs/action/NavigateToPose)
#   Goal  : x=${gx.toFixed(3)}  y=${gy.toFixed(3)}  yaw=${gyaw.toFixed(3)} rad   frame='${frameId}'
#
# The Nav2 stack must be running first:
#   ${d?.isQCarMode ? "ros2 launch qcar_bringup nav2_lanelet.launch.py qcar:=true   (QCar: in the lad_qcar container)" : "ros2 launch qcar_bringup nav2_browser_sim.launch.py sim_ns:=/ws_<canvasId>"}
#
# Override the goal at runtime without regenerating:
#   ros2 run ... --ros-args -p goal_x:=2.0 -p goal_y:=1.0 -p goal_yaw:=1.57
# =============================================================================

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('action_name', '${actionName}')
        self.declare_parameter('frame_id', '${frameId}')
        self.declare_parameter('goal_x', ${gx.toFixed(3)})
        self.declare_parameter('goal_y', ${gy.toFixed(3)})
        self.declare_parameter('goal_yaw', ${gyaw.toFixed(3)})
        self.declare_parameter('server_timeout', 10.0)

        self._action_name = self.get_parameter('action_name').value
        self._frame_id = self.get_parameter('frame_id').value
        self._gx = self.get_parameter('goal_x').value
        self._gy = self.get_parameter('goal_y').value
        self._gyaw = self.get_parameter('goal_yaw').value
        self._timeout = self.get_parameter('server_timeout').value

        self._client = ActionClient(self, NavigateToPose, self._action_name)
        self.done = False

    def send_goal(self):
        self.get_logger().info(
            f"Waiting for '{self._action_name}' action server ..."
        )
        if not self._client.wait_for_server(timeout_sec=self._timeout):
            self.get_logger().error(
                f"NavigateToPose server '{self._action_name}' not available. "
                "Is nav2_browser_sim.launch.py running?"
            )
            self.done = True
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self._frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(self._gx)
        goal.pose.pose.position.y = float(self._gy)
        goal.pose.pose.orientation.z = math.sin(self._gyaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(self._gyaw / 2.0)

        self.get_logger().info(
            f"Sending goal → x={self._gx:.2f} y={self._gy:.2f} "
            f"yaw={self._gyaw:.2f} rad (frame '{self._frame_id}')"
        )
        send_future = self._client.send_goal_async(
            goal, feedback_callback=self._on_feedback
        )
        send_future.add_done_callback(self._on_goal_response)

    def _on_feedback(self, msg):
        d = msg.feedback.distance_remaining
        self.get_logger().info(f"distance remaining: {d:.2f} m")

    def _on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error("Goal was rejected by Nav2.")
            self.done = True
            return
        self.get_logger().info("Goal accepted — navigating ...")
        result_future = handle.get_result_async()
        result_future.add_done_callback(self._on_result)

    def _on_result(self, future):
        # action GoalStatus: 4 = SUCCEEDED, 5 = CANCELED, 6 = ABORTED
        status = future.result().status
        if status == 4:
            self.get_logger().info("✅ Goal reached.")
        else:
            self.get_logger().warn(f"Navigation ended with status {status}.")
        self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = ${className}()
    node.send_goal()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
