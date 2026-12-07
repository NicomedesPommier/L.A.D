#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /opt/lad_base/install/setup.bash
exec ros2 launch /opt/lad/lad_onboard.launch.py
