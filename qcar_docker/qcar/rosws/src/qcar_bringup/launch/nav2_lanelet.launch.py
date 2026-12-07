"""
nav2_lanelet.launch.py
-----------------------------------------------------------------------------
Nav2 for the browser QCar sim on a LANELET2 map (docs/LANELET2_NAV2_INTEGRATION.md,
Phase 4). Same node set as nav2_browser_sim.launch.py (sim bridge + controller,
planner, smoother, behaviors, bt_navigator, waypoint follower, lifecycle
manager), but with config/nav2_lanelet.yaml:

  * global costmap static layer ← <sim_ns>/map (the lad_maps map server's
    lanelet occupancy grid — run a Lanelet2 Map block first)
  * Smac Hybrid-A* (forward-only Dubins car, R_min ≈ 0.5 m) + Regulated Pure
    Pursuit without rotate-in-place

Usage
-----
  ros2 launch qcar_bringup nav2_lanelet.launch.py sim_ns:=/ws_<id>
  ros2 launch qcar_bringup nav2_lanelet.launch.py qcar:=true     # physical QCar (lad_qcar container)

sim_ns also accepts the bare canvas id (with dashes): it becomes /ws_<id_with_underscores>.

Then either
  * plan only — Nav2 Planner block: goal → /compute_path_to_pose → /planned_path
    for YOUR controller blocks (set the Lanelet2 Map block's "Plan routes" off), or
  * drive end-to-end — Navigate to Pose block (NavigateToPose action).

NOTE: Nav2's own topics (/nav2_odom, /nav2_scan, /cmd_vel, action names) are
not namespaced — one Nav2 stack per container at a time.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml

from qcar_bringup.sim_ns import normalize_sim_ns


def _bringup(context):
    bringup_dir = get_package_share_directory('qcar_bringup')
    sim_ns = normalize_sim_ns(LaunchConfiguration('sim_ns').perform(context))

    # Point the static layer at THIS workspace's lanelet grid.
    params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={'map_topic': f'{sim_ns}/map'},
        convert_types=True,
    )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup_dir, 'launch', 'nav2_browser_sim.launch.py')),
            launch_arguments={'sim_ns': sim_ns, 'params_file': params,
                              'qcar': LaunchConfiguration('qcar')}.items(),
        ),
    ]


def generate_launch_description():
    bringup_dir = get_package_share_directory('qcar_bringup')

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim_ns', default_value='',
            description='Browser workspace namespace, e.g. /ws_<canvasId>.'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(bringup_dir, 'config', 'nav2_lanelet.yaml'),
            description='Nav2 parameters for lanelet maps.'),
        DeclareLaunchArgument(
            'qcar', default_value='false',
            description='Physical QCar digital twin (see nav2_browser_sim.launch.py).'),
        OpaqueFunction(function=_bringup),
    ])
