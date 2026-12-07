// =============================================================================
// route_goal.js
// Generator for the `routeGoal` RosFlow node ("Go To").
//
// Tells the Lanelet2 Map node where to go: either a map node id (SDCS node
// numbers, e.g. "10") on <ns>/goal_node, or an x/y/yaw pose on <ns>/goal_pose.
// It re-sends the goal every second until the map server reports a route on
// <ns>/route_info (so start order doesn't matter), then goes quiet.
//
// The goal is a live parameter: change goal_node / goal_x… in the sim's Params
// widget and the car re-routes on the fly.
// =============================================================================

import {
  pascalCase, enforceWorkspace, pyFloat,
  LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy,
} from "./utils";

export function generateRouteGoalCode(d) {
  if (!d) return "";
  const {
    nodeName      = "go_to_goal",
    goalMode      = "node",
    goalNode      = "10",
    goalX         = 0.0,
    goalY         = 0.0,
    goalYawDeg    = 0.0,
    goalNodeTopic = "/goal_node",
    goalPoseTopic = "/goal_pose",
    routeInfoTopic = "/route_info",
    canvasId,
  } = d;
  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const nsNode = enforceWorkspace(goalNodeTopic, ctx);
  const nsPose = enforceWorkspace(goalPoseTopic, ctx);
  const nsInfo = enforceWorkspace(routeInfoTopic, ctx);
  const mode = goalMode === "pose" ? "pose" : "node";
  const className = pascalCase(nodeName);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Go To — send a goal to the Lanelet2 Map node
# Mode : ${mode === "node" ? `map node "${goalNode}"  → ${goalNodeTopic}` : `pose (${goalX}, ${goalY}, ${goalYawDeg}°)  → ${goalPoseTopic}`}
# Done : when ${routeInfoTopic} reports ok
# Change goal_* in the Params widget to re-route while driving.
# =============================================================================

import json
import math

import rclpy
from rclpy.node import Node
${LIVE_PARAMS_IMPORT_PY}
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('goal_mode',        '${mode}')    # 'node' | 'pose'
        self.declare_parameter('goal_node',        '${String(goalNode).replace(/'/g, "")}')
        self.declare_parameter('goal_x',           ${pyFloat(goalX, 0.0)})
        self.declare_parameter('goal_y',           ${pyFloat(goalY, 0.0)})
        self.declare_parameter('goal_yaw_deg',     ${pyFloat(goalYawDeg, 0.0)})
        self.declare_parameter('goal_node_topic',  '${nsNode}')
        self.declare_parameter('goal_pose_topic',  '${nsPose}')
        self.declare_parameter('route_info_topic', '${nsInfo}')

        gp = lambda n: self.get_parameter(n).value
        self._mode = str(gp('goal_mode'))
        self._node = str(gp('goal_node'))
        self._x, self._y = float(gp('goal_x')), float(gp('goal_y'))
        self._yaw_deg = float(gp('goal_yaw_deg'))

        self._pub_node = self.create_publisher(String, gp('goal_node_topic'), 10)
        self._pub_pose = self.create_publisher(PoseStamped, gp('goal_pose_topic'), 10)
        self.create_subscription(String, gp('route_info_topic'), self._info_cb, 10)

        self._pending = True      # goal not yet acknowledged by the map server
        self._last_reason = None
        self.create_timer(1.0, self._tick)

        retarget = lambda attr: (lambda v: self._retarget(attr, v))
${liveParamsInitPy({
    goal_mode:    ["retarget('_mode')",    "live_choice('node', 'pose')"],
    goal_node:    ["retarget('_node')",    "str"],
    goal_x:       ["retarget('_x')",       "float"],
    goal_y:       ["retarget('_y')",       "float"],
    goal_yaw_deg: ["retarget('_yaw_deg')", "float"],
  })}

    def _retarget(self, attr, value):
        setattr(self, attr, value)
        self._pending = True
        self._tick()

    def _tick(self):
        if not self._pending:
            return
        if self._mode == 'node':
            self._pub_node.publish(String(data=self._node))
        else:
            msg = PoseStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = self._x, self._y
            yaw = math.radians(self._yaw_deg)
            msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self._pub_pose.publish(msg)

    def _info_cb(self, msg):
        if not self._pending:
            return
        try:
            info = json.loads(msg.data)
        except ValueError:
            return
        if info.get('ok'):
            self._pending = False
            self._last_reason = None
            self.get_logger().info(
                f"Route ready: {info.get('length', '?')} m over {len(info.get('lanelets', []))} lanelets")
        elif info.get('reason') != self._last_reason:
            self._last_reason = info.get('reason')
            self.get_logger().warn(f'Map server: {self._last_reason} (retrying)')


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
