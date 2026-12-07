# =============================================================================
# Launch file: lane_drive.launch.py
# Generated from visual blocks — edit freely.
# =============================================================================

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='lane_drive',
            executable='qcar_odometry',
        ),
        Node(
            package='lane_drive',
            executable='surround_bev',
        ),
        Node(
            package='lane_drive',
            executable='bev_lane',
        ),
        Node(
            package='lane_drive',
            executable='lane_localizer',
        ),
        Node(
            package='lane_drive',
            executable='map_server',
        ),
        Node(
            package='lane_drive',
            executable='route_tracker',
        ),
        Node(
            package='lane_drive',
            executable='steering',
        ),
        Node(
            package='lane_drive',
            executable='speed_reference',
        ),
        Node(
            package='lane_drive',
            executable='speed_controller',
        ),
        Node(
            package='lane_drive',
            executable='vehicle_interface',
        ),
        Node(
            package='lane_drive',
            executable='obstacle_detector',
        ),
    ])