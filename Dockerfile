# =============================================================================
# Dockerfile for trajectory_nav — ROS2 Humble + Gazebo + TurtleBot3
#
# Build:  docker build -t trajectory_nav .
# Run:    ./docker_run.sh   (see helper script)
# =============================================================================

FROM osrf/ros:humble-desktop-full

# Avoid interactive prompts during apt install
ENV DEBIAN_FRONTEND=noninteractive

# Install system dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip \
    python3-scipy \
    python3-numpy \
    python3-matplotlib \
    ros-humble-turtlebot3-gazebo \
    ros-humble-turtlebot3-description \
    ros-humble-turtlebot3-msgs \
    ros-humble-turtlebot3-node \
    ros-humble-turtlebot3-teleop \
    ros-humble-turtlebot3-bringup \
    ros-humble-gazebo-ros-pkgs \
    && rm -rf /var/lib/apt/lists/*

# Set TurtleBot3 model
ENV TURTLEBOT3_MODEL=burger

# Create workspace
WORKDIR /ros2_ws/src
COPY . /ros2_ws/src/trajectory_nav/

# Build the package
WORKDIR /ros2_ws
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && \
    colcon build --packages-select trajectory_nav --symlink-install"

# Source workspace on container start
RUN echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc && \
    echo 'source /ros2_ws/install/setup.bash' >> /root/.bashrc && \
    echo 'export TURTLEBOT3_MODEL=burger' >> /root/.bashrc

# Default command: launch the full simulation
CMD ["/bin/bash", "-c", \
     "source /opt/ros/humble/setup.bash && \
      source /ros2_ws/install/setup.bash && \
      export TURTLEBOT3_MODEL=burger && \
      ros2 launch trajectory_nav simulation.launch.py"]
