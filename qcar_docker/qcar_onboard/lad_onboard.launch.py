"""
lad_onboard.launch.py — what the lad_qcar container always runs.

  rosbridge :9090 + rosapi   LAD's Viz widgets, digital twin and ROS Graph
  web_video_server :8080     camera streams for LAD (encodes raw image topics)
  depth_viz                  /camera/depth_image (mono16) → /camera/depth_viz (colour)

The car's own sensor/motor nodes run on the QCar host:
  ros2 launch qcar2_nodes qcar2_lad_launch.py
"""

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='rosbridge_server', executable='rosbridge_websocket', name='rosbridge_websocket',
             parameters=[{'port': 9090, 'address': '', 'authenticate': False}]),
        Node(package='rosapi', executable='rosapi_node', name='rosapi'),
        Node(package='web_video_server', executable='web_video_server', name='web_video_server',
             # server_threads MUST stay 1. Each request loads an image_transport
             # subscriber plugin, and pluginlib isn't thread-safe: with 4 threads,
             # camera widgets opening together raced, and after one failed load
             # EVERY new stream failed ("Unable to load plugin for transport
             # 'image_transport/raw_sub'") until a restart. Frames are encoded in
             # the ROS image callbacks, not the HTTP threads, so 1 doesn't stall streams.
             parameters=[{'port': 8080, 'address': '0.0.0.0', 'default_stream_type': 'mjpeg',
                          'server_threads': 1}],
             respawn=True, respawn_delay=2.0),
        ExecuteProcess(cmd=['python3', '/opt/lad/depth_viz.py'], name='depth_viz', output='screen',
                       respawn=True, respawn_delay=2.0),
    ])
