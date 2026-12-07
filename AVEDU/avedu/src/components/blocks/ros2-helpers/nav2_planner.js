// =============================================================================
// nav2_planner.js
// Generator for the `nav2Planner` RosFlow node ("Nav2 Planner").
//
// Nav2 as a PLANNER for the student's own controllers:
//   goal (/goal_pose, e.g. the sim's 🎯 Set Goal) ─▶ Nav2 ComputePathToPose
//   (Smac Hybrid-A* on the lanelet occupancy grid) ─▶ /planned_path
// so the Route Tracker + Steering/Speed controllers drive Nav2's path exactly
// like a Lanelet2 route. Compare them: Lanelet2 routes stay in the right lane,
// a grid planner only knows "free space".
//
// Needs: a Lanelet2 Map block with "Plan routes" OFF (it still serves the map)
// and `ros2 launch qcar_bringup nav2_lanelet.launch.py sim_ns:=<ns>`.
// =============================================================================

import { pascalCase, enforceWorkspace, LIVE_PARAMS_IMPORT_PY, LIVE_PARAMS_HELPER_PY, liveParamsInitPy } from "./utils";

export function generateNav2PlannerCode(d) {
  if (!d) return "";
  const {
    nodeName   = "nav2_planner",
    goalTopic  = "/goal_pose",
    pathTopic  = "/planned_path",
    actionName = "/compute_path_to_pose",
    plannerId  = "GridBased",
    canvasId,
  } = d;
  const ctx = { canvasId, isQCarMode: d?.isQCarMode || false };
  const t = (x) => enforceWorkspace(x, ctx);
  const className = pascalCase(nodeName);

  return `#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Nav2 Planner — ${goalTopic} → Nav2 ${actionName} (${plannerId}) → ${pathTopic}
# Start = the car's current pose (Nav2 reads it from TF, published by nav2_sim_bridge).
# Needs: ${ctx.isQCarMode ? "ros2 launch qcar_bringup nav2_lanelet.launch.py qcar:=true   (in the lad_qcar container)" : "ros2 launch qcar_bringup nav2_lanelet.launch.py sim_ns:=<your ns>"}
# =============================================================================

import json
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
${LIVE_PARAMS_IMPORT_PY}
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from std_msgs.msg import String


${LIVE_PARAMS_HELPER_PY}


class ${className}(Node):
    def __init__(self):
        super().__init__('${nodeName}')

        self.declare_parameter('goal_topic',  '${t(goalTopic)}')
        self.declare_parameter('path_topic',  '${t(pathTopic)}')
        self.declare_parameter('action_name', '${actionName}')
        self.declare_parameter('planner_id',  '${plannerId}')

        gp = lambda n: self.get_parameter(n).value
        self._planner_id = str(gp('planner_id'))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self._path_pub = self.create_publisher(Path, gp('path_topic'), latched)
        self._info_pub = self.create_publisher(String, gp('path_topic').rsplit('/', 1)[0] + '/route_info', 10)
        self._client = ActionClient(self, ComputePathToPose, gp('action_name'))
        self.create_subscription(PoseStamped, gp('goal_topic'), self._goal_cb, 10)

${liveParamsInitPy({ planner_id: ["'_planner_id'", "str"] })}
        self.get_logger().info(f"Nav2 Planner ready — goals on {gp('goal_topic')}")

    def _goal_cb(self, goal):
        if not self._client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Nav2 planner_server not available — is nav2_lanelet.launch.py running?')
            return
        q = goal.pose.orientation
        if abs(q.x) + abs(q.y) + abs(q.z) + abs(q.w) < 1e-6:
            q.w = 1.0                      # sim clicks carry no heading; Nav2 needs a valid quaternion
        goal.header.frame_id = goal.header.frame_id or 'map'
        req = ComputePathToPose.Goal(goal=goal, planner_id=self._planner_id, use_start=False)
        self.get_logger().info(f'Planning to ({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f}) …')
        self._client.send_goal_async(req).add_done_callback(self._accepted)

    def _accepted(self, fut):
        handle = fut.result()
        if not handle.accepted:
            self._report(False, 'Nav2 rejected the goal')
            return
        handle.get_result_async().add_done_callback(self._done)

    def _done(self, fut):
        path = fut.result().result.path
        if not path.poses:
            self._report(False, 'Nav2 found no path (goal off the lanes or unreachable)')
            return
        self._path_pub.publish(path)
        pts = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:]))
        self._report(True, f'{len(pts)} poses, {length:.2f} m', length=round(length, 3))

    def _report(self, ok, text, **extra):
        (self.get_logger().info if ok else self.get_logger().warn)(f'Nav2 path: {text}')
        self._info_pub.publish(String(data=json.dumps({'ok': ok, 'source': 'nav2', 'reason': text, **extra})))


def main(args=None):
    rclpy.init(args=args)
    node = ${className}()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C or SIGTERM
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
`;
}
