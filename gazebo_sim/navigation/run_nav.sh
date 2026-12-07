#!/bin/bash
# For each planner: start Gazebo + slam_toolbox (no wander), drive the robot through the goals, stop.
set -m
source /opt/ros/jazzy/setup.bash
mkdir -p /ws/src && cp -r /src/slam_bot /ws/src/ && cd /ws && colcon build > /out/build.log 2>&1
source install/setup.bash
export TURTLEBOT3_MODEL=burger
GOALS="[2.0, 2.4, 3.7, 1.1, 2.5, -1.5, 0.2, 1.6]"
for A in ${ALGOS:-astar dijkstra bfs greedy dfs}; do
  xvfb-run -a -s "-screen 0 1280x720x24" ros2 launch slam_bot sim_slam.launch.py auto_explore:=false rviz:=false > /out/launch_$A.log 2>&1 &
  L=$!
  sleep 40
  timeout 900 ros2 run slam_bot nav --ros-args -p algorithm:=$A -p "goals:=$GOALS" -p use_sim_time:=true -p out_dir:=/out > /out/nav_$A.log 2>&1
  echo "$A exit $?" >> /out/runs.txt
  kill -INT $L; sleep 5; pkill -9 -f gz; pkill -9 -f ros2; pkill -9 -f slam_toolbox; sleep 3
done
echo done >> /out/runs.txt
