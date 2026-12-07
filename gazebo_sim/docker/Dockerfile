FROM ros:jazzy-ros-base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-slam-toolbox ros-jazzy-turtlebot3-gazebo ros-jazzy-turtlebot3-description \
      ros-jazzy-nav2-map-server ros-jazzy-rviz2 ros-jazzy-rosbag2-storage-mcap \
      xvfb mesa-utils procps \
    && rm -rf /var/lib/apt/lists/*
ENV TURTLEBOT3_MODEL=burger
