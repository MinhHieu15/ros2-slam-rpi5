#!/bin/bash
# Build slam_bot, run the Gazebo SLAM demo headless, record a bag and save the map.
set -m   # job control, so background jobs receive SIGINT
source /opt/ros/jazzy/setup.bash
mkdir -p /ws/src && cp -r /repo/slam_bot /ws/src/ && cd /ws
colcon build --symlink-install 2>&1 | tail -5 | tee /out/build.log
source install/setup.bash
export TURTLEBOT3_MODEL=burger
RUN_S=${RUN_S:-300}

xvfb-run -a -s "-screen 0 1280x720x24" ros2 launch slam_bot sim_slam.launch.py rviz:=false > /out/launch.log 2>&1 &
sleep 40
ros2 topic list > /out/topics.txt 2>&1
timeout 10 ros2 topic hz /scan > /out/scan_hz.txt 2>&1
timeout 10 ros2 topic echo --once /cmd_vel > /out/cmd_vel.txt 2>&1
ros2 bag record -s mcap -o /out/tb3_bag /scan /odom /tf /tf_static /clock > /out/bag.log 2>&1 &
BAG=$!
for i in $(seq 1 $((RUN_S/30))); do
  sleep 30
  ps -C async_slam_toolbox_node -o %cpu=,rss= | head -1 | sed "s/^/t=$((i*30))s cpu,rss_kb: /" >> /out/cpu.txt
  ros2 run nav2_map_server map_saver_cli -f /out/map_t$((i*30)) --ros-args -p use_sim_time:=true > /dev/null 2>&1
done
kill -INT $BAG; wait $BAG
ros2 run nav2_map_server map_saver_cli -f /out/map_final --ros-args -p use_sim_time:=true > /out/map_saver.log 2>&1
ros2 bag info /out/tb3_bag > /out/bag_info.txt 2>&1
python3 /odom_path.py > /out/odom_path.txt 2>&1
pkill -INT -f "ros2 launch"; sleep 5; pkill -9 -f gz; true
echo done
