# Reuses the already-cached osrf/ros:humble-desktop image (0 MB base download)
# and installs only the exact packages required for Gazebo + Nav2 + HRI simulation.
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble

RUN apt-get update && apt-get install -y --no-install-recommends \
    libserial-dev \
    ros-humble-diff-drive-controller \
    ros-humble-gz-ros2-control \
    ros-humble-joint-state-broadcaster \
    ros-humble-nav2-amcl \
    ros-humble-nav2-behaviors \
    ros-humble-nav2-bt-navigator \
    ros-humble-nav2-controller \
    ros-humble-nav2-lifecycle-manager \
    ros-humble-nav2-map-server \
    ros-humble-nav2-planner \
    ros-humble-nav2-regulated-pure-pursuit-controller \
    ros-humble-nav2-rotation-shim-controller \
    ros-humble-nav2-smac-planner \
    ros-humble-nav2-smoother \
    ros-humble-robot-localization \
    ros-humble-ros-gz-bridge \
    ros-humble-ros-gz-sim \
    ros-humble-rosbridge-server \
    ros-humble-twist-mux \
    ros-humble-xacro \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros_ws

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "[ -f /ros_ws/install/setup.bash ] && source /ros_ws/install/setup.bash" >> /root/.bashrc

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
