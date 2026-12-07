# usage: round.sh <name> <offset> <speed> <duration>
N=$1; OFF=$2; V=$3; D=$4
cd /home/nvidia/lad_ws/bags/steer
docker exec -d -w /home/nvidia/lad_ws/bags/steer lad_qcar bash -c "source /opt/ros/humble/setup.bash; exec ros2 bag record -o bag_$N /qcar2_imu /qcar2_joint /qcar2_motor_speed_cmd /camera/csi_front/compressed > rec_$N.log 2>&1"
sleep 2
docker exec -w /home/nvidia/lad_ws/bags/steer lad_qcar bash -c "source /opt/ros/humble/setup.bash; source /home/nvidia/lad_ws/install/setup.bash; python3 steer_round.py $OFF $V $D $N.json"
sleep 1
docker exec lad_qcar pkill -INT -f "ros2 bag [r]ecord -o bag_$N"
sleep 2
docker exec -w /home/nvidia/lad_ws/bags/steer lad_qcar python3 analyze_round.py $N.json
ls -d bag_$N 2>/dev/null && du -sh bag_$N
