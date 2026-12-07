# =============================================================================
# lad_qcar — LAD's onboard container for the physical QCar 2 (arm64, Jetson).
#
# The Quanser hardware nodes (lidar, cameras, motors) stay on the QCar host:
# they need Quanser's SDK (Ubuntu 20.04 only), its license manager and the
# car's SPI/I2C/USB devices. Everything LAD adds runs here instead, so a broken
# student package or pip install can't damage the robot's own setup:
#   rosbridge :9090 + rosapi   → LAD widgets, digital twin, ROS Graph
#   web_video_server :8080     → camera view in LAD
#   qcar2_interfaces           → decode/publish MotorCommands
#   lad_maps + /maps           → Lanelet2 map server for the driving stack
#   Nav2 + qcar_bringup        → Nav2 Planner / Navigate to Pose / Park blocks
#                                (ros2 launch qcar_bringup nav2_lanelet.launch.py qcar:=true)
#   ~/lad_ws (mounted)         → code written in LAD, built and run here
#
# Built ON the QCar by run.sh (scripts/deploy_qcar_onboard.py uploads the
# context: this folder + src/qcar2_interfaces, src/lad_maps, src/qcar_bringup
# and maps/).
# =============================================================================
FROM ros:humble-ros-base

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-rosbridge-suite \
        ros-humble-web-video-server \
        ros-humble-image-transport-plugins \
        ros-humble-cv-bridge \
        ros-humble-tf2-ros \
        ros-humble-lanelet2 \
        ros-humble-lanelet2-python \
        ros-humble-lanelet2-projection \
        ros-humble-nav2-common \
        ros-humble-nav2-msgs \
        ros-humble-nav2-costmap-2d \
        ros-humble-nav2-controller \
        ros-humble-nav2-planner \
        ros-humble-nav2-smoother \
        ros-humble-nav2-behaviors \
        ros-humble-nav2-bt-navigator \
        ros-humble-nav2-waypoint-follower \
        ros-humble-nav2-lifecycle-manager \
        ros-humble-nav2-smac-planner \
        ros-humble-nav2-regulated-pure-pursuit-controller \
        python3-colcon-common-extensions \
        python3-pip \
        python3-opencv \
        python3-yaml \
        nano less iproute2 \
    && rm -rf /var/lib/apt/lists/*

# numpy < 2: Humble's cv_bridge / OpenCV are built against numpy 1.x, and
# onnxruntime would otherwise pull numpy 2 in (same pin as qcar_docker/Dockerfile).
RUN pip3 install --no-cache-dir "numpy<2" onnxruntime

# Same uid as the host's nvidia user, so files LAD writes over SFTP and files
# colcon builds here have one owner.
RUN useradd -m -u 1000 -s /bin/bash nvidia

# Packages every LAD workspace needs, as an underlay below ~/lad_ws.
COPY src/ /opt/lad_base/src/
RUN source /opt/ros/humble/setup.bash \
    && cd /opt/lad_base && colcon build && rm -rf build log

COPY maps/ /maps/
COPY fastdds_udp.xml lad_onboard.launch.py entrypoint.sh depth_viz.py /opt/lad/
RUN chmod +x /opt/lad/entrypoint.sh

# Host ↔ container DDS over UDP only (see fastdds_udp.xml).
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/opt/lad/fastdds_udp.xml

RUN printf '%s\n' \
        'source /opt/ros/humble/setup.bash' \
        'source /opt/lad_base/install/setup.bash' \
        '[ -f ~/lad_ws/install/setup.bash ] && source ~/lad_ws/install/setup.bash' \
        >> /home/nvidia/.bashrc

USER nvidia
WORKDIR /home/nvidia/lad_ws
ENTRYPOINT ["/opt/lad/entrypoint.sh"]
