# ROS 2 Humble on Ubuntu 22.04 for Raspberry Pi 5 (ARM64)
FROM ros:humble-ros-base

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake git libeigen3-dev \
    python3-colcon-common-extensions python3-empy \
    ros-humble-eigen3-cmake-module ros-humble-rosidl-default-generators \
    && rm -rf /var/lib/apt/lists/*

# Keep parallel compilation bounded on the Pi. Cache the dependencies separately.
SHELL ["/bin/bash", "-ec"]
WORKDIR /ros2_ws
ARG MAKEFLAGS=-j2
ARG CMAKE_BUILD_PARALLEL_LEVEL=2

COPY src/px4_msgs src/px4_msgs
RUN source /opt/ros/humble/setup.bash && \
    colcon build --executor sequential --packages-select px4_msgs \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF && \
    rm -rf build log

COPY src/px4-ros2-interface-lib src/px4-ros2-interface-lib
RUN source /opt/ros/humble/setup.bash && source install/setup.bash && \
    colcon build --executor sequential --packages-select px4_ros2_cpp \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF && \
    rm -rf build log

COPY src/collision_avoidance src/collision_avoidance
RUN source /opt/ros/humble/setup.bash && source install/setup.bash && \
    colcon build --executor sequential --packages-select collision_avoidance \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
      '-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG' && \
    rm -rf build log

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
