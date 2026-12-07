from setuptools import find_packages, setup

package_name = 'qcar_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nvidia',
    maintainer_email='nvidia@todo.todo',
    description='QCar 2 keyboard teleop, generated from RosFlow blocks',
    license='MIT',
    entry_points={'console_scripts': ['teleop = qcar_teleop.teleop:main']},
)
