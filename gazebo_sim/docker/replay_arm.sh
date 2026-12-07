#!/bin/bash
# Replay the recorded Gazebo bag through slam_toolbox on linux/arm64 (Pi 5 architecture).
set -m
source /opt/ros/jazzy/setup.bash
uname -m > /out_arm/arch.txt
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true \
  slam_params_file:=/repo/slam_bot/config/slam_toolbox.yaml > /out_arm/slam.log 2>&1 &
sleep 20
START=$(date +%s)
ros2 bag play /bag --clock 100 --topics /scan /odom /tf /tf_static > /out_arm/play.log 2>&1 &
PLAY=$!
while kill -0 $PLAY 2>/dev/null; do
  sleep 20
  top -b -n 2 -d 5 | awk '/async_slam/ {l=$0} END {print l}' >> /out_arm/top.txt
done
echo "wall time for bag play: $(( $(date +%s) - START )) s" > /out_arm/timing.txt
sleep 5
ros2 run nav2_map_server map_saver_cli -f /out_arm/map_arm --ros-args -p use_sim_time:=true > /out_arm/map_saver.log 2>&1
grep -c "Registering\|Failed\|dropped" /out_arm/slam.log >> /out_arm/timing.txt
pkill -INT -f "ros2 launch"; sleep 3; true
