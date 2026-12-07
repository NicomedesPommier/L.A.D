import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'lane_drive'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@todo.todo',
    description='QCar on camera-corrected odometry, generated from RosFlow blocks',
    license='MIT',
    entry_points={
        'console_scripts': [
            'qcar_odometry = lane_drive.qcar_odometry:main',
            'surround_bev = lane_drive.surround_bev:main',
            'bev_lane = lane_drive.bev_lane:main',
            'lane_localizer = lane_drive.lane_localizer:main',
            'map_server = lane_drive.map_server:main',
            'route_tracker = lane_drive.route_tracker:main',
            'steering = lane_drive.steering:main',
            'speed_reference = lane_drive.speed_reference:main',
            'speed_controller = lane_drive.speed_controller:main',
            'vehicle_interface = lane_drive.vehicle_interface:main',
            'obstacle_detector = lane_drive.obstacle_detector:main',
            'bev_calibration = lane_drive.bev_calibration:main',
        ],
    },
)
