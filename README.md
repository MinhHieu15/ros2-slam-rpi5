# ROS 2 SLAM on Raspberry Pi 5

2D SLAM for a mobile robot. The repo has three parts:

- `python_sim/`: a graph SLAM written from scratch in Python (ICP scan matching, loop closure, pose graph optimisation, occupancy grid) and run on a simulated indoor environment.
- `slam_bot/`: a ROS 2 Jazzy package that runs `slam_toolbox` on a TurtleBot3 in Gazebo or on a Raspberry Pi 5 with an RPLIDAR, plus a navigation node and an offline benchmark for five grid path planners.
- `gazebo_sim/`: results of running the package in Gazebo: SLAM map, recorded bag, arm64 replay, and the planner comparison.

![Odometry vs graph SLAM](python_sim/results/map_comparison.png)

## Python graph SLAM
The simulated robot drives 71 m through three rooms with doors and furniture. It carries a 360-beam LiDAR (8 m range, 1.5 cm noise) and wheel odometry with 1.5 % scale error, noise and a 0.006 rad/s gyro bias.

1. **Front end.** A keyframe is added every 0.3 m or 15°. Each new scan is aligned with ICP to a submap of the last six keyframes, starting from the odometry guess.
2. **Loop closure.** When the robot comes within 2 m of a keyframe at least 40 keyframes old, the scan is matched against that part of the map. The match is kept only if over 85 % of points fall within 10 cm and the RMS error is under 4 cm.
3. **Back end.** Keyframe poses and the relative-pose constraints form a pose graph, solved with `scipy.optimize.least_squares` using a sparse Jacobian after every accepted loop closure.
4. **Map.** A log-odds occupancy grid at 5 cm resolution is built from the optimised poses.

| | ATE RMSE | Max error | Heading RMSE |
|---|---|---|---|
| Odometry only | 2.34 m | 5.44 m | 32.7° |
| Graph SLAM (260 keyframes, 38 loop closures) | 0.020 m | 0.045 m | 0.30° |

![Trajectories](python_sim/results/trajectories.png)
![Error over time](python_sim/results/error_over_time.png)

Trajectories for every keyframe (ground truth, odometry and SLAM) are in `python_sim/results/trajectories.csv`, and the final map is `python_sim/results/map_slam.png`.

```bash
pip install numpy scipy matplotlib
cd python_sim && python slam2d.py
```

## ROS 2 package
```
 Gazebo / RPLIDAR ──/scan──► slam_toolbox ──/map, TF map→odom──► RViz2
        ▲                         ▲
        │ /cmd_vel                │ TF odom→base_link (odometry)
   wander node ◄──/scan───────────┘
```

In simulation the `wander` node drives the TurtleBot3 around and steers away from obstacles using the LiDAR, so the map builds without teleop. On the real robot the Pi runs the RPLIDAR driver and `slam_toolbox`, and RViz runs on a laptop on the same network.

### Setup
```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-turtlebot3-gazebo \
                 ros-jazzy-turtlebot3-description ros-jazzy-rplidar-ros
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/MinhHieu15/ros2-slam-rpi5.git
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

### Simulation
```bash
export TURTLEBOT3_MODEL=burger
ros2 launch slam_bot sim_slam.launch.py
ros2 run nav2_map_server map_saver_cli -f ~/maps/tb3_world
```

### Raspberry Pi 5
```bash
ros2 launch slam_bot rpi5_slam.launch.py serial_port:=/dev/ttyUSB0
```
On the laptop, with the same `ROS_DOMAIN_ID`:
```bash
rviz2 -d $(ros2 pkg prefix slam_bot)/share/slam_bot/config/slam.rviz
```
`config/slam_toolbox.yaml` updates the map less often than the defaults to keep the CPU load down on the Pi. The robot's base driver publishes `odom → base_link` from wheel odometry.

### `wander` parameters
| Parameter | Default | |
|---|---|---|
| `linear_speed` | 0.15 m/s | forward speed |
| `angular_speed` | 0.8 rad/s | turn rate when avoiding |
| `safe_distance` | 0.45 m | clearance needed ahead |
| `stamped` | true | publish `TwistStamped` instead of `Twist` |

## Gazebo experiments (simulation only)
Everything in this section ran in Gazebo Harmonic with a TurtleBot3 burger, inside Docker (`ros:jazzy-ros-base`). Nothing here has run on a real Raspberry Pi 5 yet.

### SLAM map
`gazebo_sim/docker/run_sim.sh` builds the package, runs `sim_slam.launch.py` headless with the `wander` node, records a bag and saves the map.

- The robot drove 24.2 m in 167 s of simulated time. Source: `gazebo_sim/logs/odom_path.txt`.
- `slam_toolbox` used 12–16 % CPU and about 58 MB of RAM. Source: `gazebo_sim/logs/cpu.txt`.
- The bag in `gazebo_sim/bag/tb3_bag/` holds 187 s of `/scan`, `/odom`, `/tf`, `/tf_static` and `/clock` (21 MB, MCAP).

![Gazebo map with odometry path](gazebo_sim/maps/map_with_path.png)

### arm64 replay (Pi 5 chip type, emulated)
`gazebo_sim/docker/replay_arm.sh` plays the same bag through `slam_toolbox` in a `linux/arm64` container under QEMU emulation.

- The 187 s bag played in 203 s of wall time.
- The map came out the same shape: `gazebo_sim/maps/map_arm.png`.
- This shows the package and config run on arm64. It says nothing about real Pi 5 speed, because QEMU emulation is much slower than the real chip.

### Path planners
`slam_bot/planners.py` has BFS, DFS, Dijkstra, Greedy best-first and A* on the occupancy grid:
- moves are 8-connected, with no corner cutting;
- obstacles are inflated by 0.2 m;
- A* and Greedy use the octile distance as heuristic.

Two nodes use them:
- `bench`: an offline benchmark on a saved map.
- `nav`: drives the robot through a list of goals. It plans on the live `/map`, takes the pose from `slam_toolbox`, and follows the path with pure pursuit (0.25 m lookahead, 0.15 m/s).

```bash
ros2 run slam_bot bench --map gazebo_sim/maps/map_final.yaml --pairs 200 --out bench.csv
ros2 run slam_bot nav --ros-args -p algorithm:=astar -p goals:="[2.0, 2.4, 3.7, 1.1]" -p use_sim_time:=true
```

**Benchmark.** 200 random start/goal pairs at least 1 m apart on the SLAM map, median over the pairs. Raw data: `gazebo_sim/navigation/results/bench_amd64.csv`.

| Planner | Time | Cells expanded | Path length vs shortest |
|---|---|---|---|
| A* | 0.98 ms | 165 | always shortest |
| Dijkstra | 16.1 ms | 2,938 | always shortest |
| BFS | 10.1 ms | 2,962 | shortest in 96 % of pairs, at most +15 % |
| Greedy | 0.33 ms | 44 | shortest in 58 % of pairs, at most +28 % |
| DFS | 10.7 ms | 2,854 | 22.8× longer on average, at most 79× |

![Planner benchmark](gazebo_sim/navigation/figures/bench_bars.png)
![Cells explored for one start/goal pair](gazebo_sim/navigation/figures/explored.png)

The same benchmark on arm64 (`bench_arm64.csv`) gives identical paths, cell counts and lengths in all 1,000 rows. Only the times differ, because of emulation.

**Driving in Gazebo.** Each planner drove the robot through the same 4 goals (`gazebo_sim/navigation/run_nav.sh`). Per-goal results: `gazebo_sim/navigation/results/nav_*.csv`. Driven tracks: `track_*.csv`.

- **A\*, Dijkstra, BFS and Greedy** reached 4 / 4 goals, each in about 87 s and 12 m of driving. The final error was 0.11–0.12 m, which is just inside the 0.12 m goal tolerance.
- **DFS** planned a 76 m path to the first goal and gave up after the 120 s timeout. The `slam_toolbox` pose drifted on the way: the logged track crosses a pillar. From where the robot stopped, no path was found to goals 2–4.
- The closest LiDAR reading during the runs was 0.12 m, so the 0.2 m inflation leaves little margin.

![Gazebo tracks](gazebo_sim/navigation/figures/gazebo_tracks.png)

The figures are made by `gazebo_sim/navigation/bench_figs.py` and `nav_figs.py`.

**Limits**
- All navigation results are from simulation.
- A*, BFS, DFS, Dijkstra and Greedy only plan the path. Localization comes from `slam_toolbox`.
- The scripts in `gazebo_sim/` use the paths of the Docker container they ran in (`/repo`, `/src`, `/out`). Mount the repo there, or edit the paths, to run them again.
