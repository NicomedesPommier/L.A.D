#!/usr/bin/env python3
# =============================================================================
# 🧩 This file was generated from visual blocks!
# You can edit it as text, but re-opening it will show the block editor.
# =============================================================================
#
# Lanelet2 Map — open a map and plan routes on it
# Map      : sdcs_city
# Start    : /odom            (the car's pose)
# Goal     : /goal_pose       (click 🎯 Set Goal in the simulator)
#            /goal_node       (std_msgs/String, e.g. "10")
# Route  → : /planned_path    (nav_msgs/Path — wire a follower to it)
# Map    → : /lanelet_map/markers · /map (OccupancyGrid for Nav2)
#
# The map server itself is the lad_maps package (installed in the container):
#   lad_maps/routing.py — lane matching + Lanelet2 routing, worth reading!
# =============================================================================

import rclpy
from lad_maps.lanelet2_map_server import Lanelet2MapServer

# Launch-file / --ros-args parameters still override these.
DEFAULTS = {
    'map_yaml': 'sdcs_city',
    'sim_ns': '',
    'heading_tolerance_deg': 60.000,
    'max_snap_distance': 0.600,
    'path_step': 0.050,
    'goal_tag': 'sdcs_to',
    'show_lanelet_ids': False,
    'route_goals': True,
    'publish_grid': True,
}


def main(args=None):
    rclpy.init(args=args)
    node = Lanelet2MapServer('lanelet2_map_server', defaults=DEFAULTS)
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
