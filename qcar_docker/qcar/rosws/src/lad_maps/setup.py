from setuptools import setup

package_name = 'lad_maps'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/map_server.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='isoLina',
    maintainer_email='you@example.com',
    description='Lanelet2 maps for L.A.D: map server + lane-level routing',
    license='MIT',
    entry_points={
        'console_scripts': [
            'lanelet2_map_server = lad_maps.lanelet2_map_server:main',
        ],
    },
)
