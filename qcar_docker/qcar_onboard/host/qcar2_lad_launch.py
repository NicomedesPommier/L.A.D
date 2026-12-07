# QCar2 hardware bringup for LAD — runs on the QCar HOST (not in the container).
# Quanser's nodes plus the lidar TF, with all four CSI cameras (Quanser's
# qcar2_launch.py opens only camera 0). rosbridge, rosapi and web_video_server
# run in the lad_qcar container (qcar_docker/qcar_onboard).
#
#   ros2 launch qcar2_nodes qcar2_lad_launch.py
#   ros2 launch qcar2_nodes qcar2_lad_launch.py rgbd_width:=1280 rgbd_height:=720 csi:=front,right
#
# Topics: /camera/csi_{front,right,back,left}, /camera/color_image, /camera/depth_image (mono16, mm),
#         /scan, /qcar2_imu, /qcar2_battery, /qcar2_joint; motors from /qcar2_motor_speed_cmd.
# RealSense defaults to 640x480: at 1280x720 a colour+depth pair is ~140 MB/s
# of raw images into the container, and every web view has to downscale it.
#
# Installed into ~/ros2/src/qcar2_nodes/launch/ by scripts/deploy_qcar_onboard.py.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# CSI camera numbers on the physical QCar 2. Quanser's QLabs numbering
# (qvl QLabsQCar2.m: right 0, back 1, left 2, front 3) has left and front the
# other way round on LAD's real car: camera 2 looks forward (checked on the car).
CSI = {'right': 0, 'back': 1, 'front': 2, 'left': 3}


def _csi_node(name, num):
    # Remap the image_transport base topic and its plugin sub-topics so the
    # four nodes don't collide on camera/csi_image[/compressed].
    base = f'/camera/csi_{name}'
    return Node(package='qcar2_nodes', executable='csi', name=f'csi_{name}',
                parameters=[{'camera_num': num}],
                remappings=[('camera/csi_image', base)] + [
                    (f'camera/csi_image/{p}', f'{base}/{p}')
                    for p in ('compressed', 'compressedDepth', 'theora')])


def _nodes(context):
    wanted = [c.strip() for c in LaunchConfiguration('csi').perform(context).split(',') if c.strip()]
    if wanted == ['all']:
        wanted = list(CSI)
    unknown = [c for c in wanted if c not in CSI]
    if unknown:
        raise RuntimeError(f'csi:= unknown camera(s) {unknown}; use all or any of {list(CSI)}')
    w, h = (int(LaunchConfiguration(k).perform(context)) for k in ('rgbd_width', 'rgbd_height'))
    return [
        Node(package='qcar2_nodes', executable='lidar', name='Lidar'),
        Node(package='qcar2_nodes', executable='rgbd', name='RealsenseCamera',
             parameters=[{'frame_width_rgb': w, 'frame_height_rgb': h,
                          'frame_width_depth': w, 'frame_height_depth': h}]),
        Node(package='qcar2_nodes', executable='qcar2_hardware', name='qcar2_hardware'),
        Node(package='qcar2_nodes', executable='fixed_lidar_frame', name='fixed_lidar_frame'),
    ] + [_csi_node(name, CSI[name]) for name in wanted]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('csi', default_value='all',
                              description='CSI cameras to open: all, or a list of front,right,back,left'),
        DeclareLaunchArgument('rgbd_width', default_value='640', description='RealSense colour+depth width'),
        DeclareLaunchArgument('rgbd_height', default_value='480', description='RealSense colour+depth height'),
        OpaqueFunction(function=_nodes),
    ])
