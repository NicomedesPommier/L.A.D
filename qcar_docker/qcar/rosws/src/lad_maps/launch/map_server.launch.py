"""
map_server.launch.py — open a Lanelet2 map for one browser workspace.

  ros2 launch lad_maps map_server.launch.py sim_ns:=/ws_<id> map_yaml:=/maps/sdcs_city.yaml

Then give it a goal:
  ros2 topic pub --once /ws_<id>/goal_node std_msgs/String "{data: '10'}"
  (or click a goal in the simulator / publish /ws_<id>/goal_pose)
and run any path-follower block on /ws_<id>/planned_path.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_ns = LaunchConfiguration('sim_ns')
    map_yaml = LaunchConfiguration('map_yaml')
    return LaunchDescription([
        DeclareLaunchArgument('sim_ns', default_value='',
                              description='Browser workspace namespace, e.g. /ws_<canvasId>.'),
        DeclareLaunchArgument('map_yaml', default_value='/maps/sdcs_city.yaml',
                              description='Sidecar YAML of the Lanelet2 map to open.'),
        Node(
            package='lad_maps',
            executable='lanelet2_map_server',
            name='lanelet2_map_server',
            output='screen',
            parameters=[{'sim_ns': sim_ns, 'map_yaml': map_yaml}],
        ),
    ])
