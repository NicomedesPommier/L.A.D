"""
nav2_browser_sim.launch.py
-----------------------------------------------------------------------------
Full Nav2 stack for the browser (Rapier/Three.js) QCar simulator.

Brings up, all with use_sim_time:=false:
  * nav2_sim_bridge      — re-stamps the browser /odom + /scan to wall clock,
                           broadcasts map->odom->base_link->lidar_link TF, and
                           relays Nav2's /cmd_vel back to the sim namespace.
  * controller_server    — RegulatedPurePursuit (emits /cmd_vel)
  * planner_server       — NavFn global planner
  * smoother_server, behavior_server, bt_navigator, waypoint_follower
  * lifecycle_manager    — autostart-configures + activates the stack

MAPLESS: no map_server / AMCL. The bridge publishes a static identity map->odom
(the browser pose is ground truth), so both costmaps are rolling-window.

Usage
-----
  # Find your workspace namespace first (look for /ws_<id>/odom):
  ros2 topic list | grep odom

  ros2 launch qcar_bringup nav2_browser_sim.launch.py sim_ns:=/ws_<id>

Then send a goal (any of):
  * run the generated "Navigate to Pose" block node, or
  * ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
      "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}}}}"

The goal is in the "map" frame == sim world coordinates (world_x = sim_x,
world_y = -sim_z).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('qcar_bringup')
    default_params = os.path.join(bringup_dir, 'config', 'nav2_browser_sim.yaml')

    declare_args = [
        DeclareLaunchArgument(
            'sim_ns', default_value='',
            description='Browser workspace namespace, e.g. /ws_<canvasId>. '
                        'Empty = root topics.'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Nav2 parameters YAML.'),
        DeclareLaunchArgument(
            'lidar_yaw_offset', default_value='0.0',
            description='Yaw (rad) of base_link->lidar_link if scan angle-0 is '
                        'not straight forward. Tune if obstacles look rotated.'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Auto-configure and activate the Nav2 lifecycle nodes.'),
        DeclareLaunchArgument(
            'qcar', default_value='false',
            description='Physical QCar (digital twin, run in the lad_qcar container): no '
                        'scan, Nav2 output on /cmd_vel_nav, converted to MotorCommands on '
                        '/qcar2_motor_speed_cmd by the bridge.'),
    ]
    return LaunchDescription(declare_args + [OpaqueFunction(function=_nodes)])


def _nodes(context):
    sim_ns = LaunchConfiguration('sim_ns')
    params_file = LaunchConfiguration('params_file')
    lidar_yaw_offset = LaunchConfiguration('lidar_yaw_offset')
    autostart = LaunchConfiguration('autostart')
    qcar = LaunchConfiguration('qcar').perform(context).lower() in ('true', '1', 'yes')
    # QCar mode: the Vehicle Interface block owns /cmd_vel, so Nav2's velocity
    # output goes to /cmd_vel_nav and the bridge turns it into motor commands.
    cmd_remap = [('cmd_vel', '/cmd_vel_nav')] if qcar else []
    qcar_bridge = {
        'use_scan': False,
        'cmd_in_topic': '/cmd_vel_nav',
        'motor_topic': '/qcar2_motor_speed_cmd',
    } if qcar else {}

    # Nodes the lifecycle_manager will bring up, in order.
    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
    ]

    bridge = Node(
        package='qcar_bringup',
        executable='nav2_sim_bridge',
        name='nav2_sim_bridge',
        output='screen',
        parameters=[{
            'sim_ns': sim_ns,
            'lidar_yaw_offset': lidar_yaw_offset,
            'use_sim_time': False,
            **qcar_bridge,
        }],
    )

    controller = Node(
        package='nav2_controller', executable='controller_server',
        name='controller_server', output='screen',
        parameters=[params_file, {'use_sim_time': False}],
        remappings=cmd_remap,
    )
    smoother = Node(
        package='nav2_smoother', executable='smoother_server',
        name='smoother_server', output='screen',
        parameters=[params_file, {'use_sim_time': False}],
    )
    planner = Node(
        package='nav2_planner', executable='planner_server',
        name='planner_server', output='screen',
        parameters=[params_file, {'use_sim_time': False}],
    )
    behaviors = Node(
        package='nav2_behaviors', executable='behavior_server',
        name='behavior_server', output='screen',
        parameters=[params_file, {'use_sim_time': False}],
        remappings=cmd_remap,
    )
    bt_nav = Node(
        package='nav2_bt_navigator', executable='bt_navigator',
        name='bt_navigator', output='screen',
        parameters=[params_file, {'use_sim_time': False}],
    )
    waypoints = Node(
        package='nav2_waypoint_follower', executable='waypoint_follower',
        name='waypoint_follower', output='screen',
        parameters=[params_file, {'use_sim_time': False}],
    )
    lifecycle_mgr = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': autostart,
            'node_names': lifecycle_nodes,
        }],
    )

    return [
        bridge,
        controller,
        smoother,
        planner,
        behaviors,
        bt_nav,
        waypoints,
        lifecycle_mgr,
    ]
