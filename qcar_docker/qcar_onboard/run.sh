#!/bin/bash
# Build and (re)start the lad_qcar container. Runs ON the QCar, from the folder
# scripts/deploy_qcar_onboard.py uploads (~/lad_onboard).
#
#   network host : rosbridge/web_video_server use the car's ports; DDS reaches the host's nodes
#   ipc host     : shares /dev/shm with the host (only matters if fastdds_udp.xml is dropped)
#   ~/lad_ws     : LAD's QCar workspace (files written over SFTP, built in here)
set -e
cd "$(dirname "$0")"
mkdir -p "$HOME/lad_ws/src" "$HOME/lad_ws/maps"

docker build --progress=plain -t lad_qcar:latest .
docker rm -f lad_qcar >/dev/null 2>&1 || true
docker run -d --name lad_qcar --restart unless-stopped \
    --network host --ipc host \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
    -v "$HOME/lad_ws:/home/nvidia/lad_ws" \
    lad_qcar:latest
echo "lad_qcar running: rosbridge on port 9090, web_video_server on port 8080 (the QCar's own IP)"
