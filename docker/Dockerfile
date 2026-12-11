# Optional: DaNILo on ROS 2 Foxy for PCs that cannot install Foxy natively (Ubuntu 22.04/24.04).
# The robot's Jetson runs Foxy natively (README, "ROS 2 workspace").
#   docker build -t danilo:foxy -f docker/Dockerfile .
#   docker run -it --rm --network host --privileged -v /dev:/dev -v ~/bags:/root/bags danilo:foxy \
#       ros2 launch ros_dani dani_record.launch.py
ARG BASE=ros:foxy-ros-base
FROM ${BASE}

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# Foxy is end-of-life: the official image points apt at snapshots.ros.org; packages.ros.org still
# serves the Foxy packages, including rosbag2_storage_mcap.
RUN apt-get update && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
 && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu focal main" \
      > /etc/apt/sources.list.d/ros2.list \
 && rm -f /etc/apt/sources.list.d/ros2-snapshots.list \
 && apt-get update && apt-get install -y --no-install-recommends \
      git build-essential cmake python3-colcon-common-extensions python3-vcstool python3-serial \
      libeigen3-dev libtbb-dev \
      ros-foxy-launch-ros ros-foxy-tf2-ros ros-foxy-nav-msgs ros-foxy-sensor-msgs ros-foxy-std-srvs \
      ros-foxy-ros2bag ros-foxy-rosbag2-transport ros-foxy-rosbag2-storage-mcap \
      ros-foxy-teleop-twist-keyboard \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /root/dani_ws
COPY dani.repos /root/dani_ws/dani.repos
RUN mkdir -p src && cd src && vcs import < ../dani.repos \
 && cd YDLidar-SDK && mkdir -p build && cd build && cmake .. && make -j"$(nproc)" && make install && ldconfig \
 && rm -rf /root/dani_ws/src/YDLidar-SDK

COPY ros_dani src/DaNILo/ros_dani
COPY dani_kiss_icp src/DaNILo/dani_kiss_icp
RUN source /opt/ros/foxy/setup.bash && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && rm -rf build log

RUN echo 'source /opt/ros/foxy/setup.bash && source /root/dani_ws/install/setup.bash' >> /root/.bashrc
COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
