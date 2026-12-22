# Supply a native, board-matched JetPack development image with ROS 2, nvcc
# and TensorRT already installed. Do not pick a JetPack version on x86.
ARG JETSON_ROS_IMAGE=batch-lio:jetpack-ros-devel
FROM ${JETSON_ROS_IMAGE}
SHELL ["/bin/bash", "-c"]
ARG LIVOX_REVISION=524e14a1ec714e427bde729a8f869bb7acd8507d
ARG CUDA_ARCH
ARG JOBS=2
RUN test "$(uname -m)" = aarch64 && test -n "$CUDA_ARCH" && \
    test -f "/opt/ros/$ROS_DISTRO/setup.bash" && nvcc --version
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake git libpcl-dev libeigen3-dev libgoogle-glog-dev libomp-dev \
    python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml \
    ros-${ROS_DISTRO}-ament-cmake-auto ros-${ROS_DISTRO}-ament-cmake-gtest \
    ros-${ROS_DISTRO}-ament-lint-auto ros-${ROS_DISTRO}-ament-lint-common \
    ros-${ROS_DISTRO}-launch-ros ros-${ROS_DISTRO}-launch-testing-ament-cmake \
    ros-${ROS_DISTRO}-pcl-conversions ros-${ROS_DISTRO}-rclcpp-components \
    ros-${ROS_DISTRO}-tf2-ros ros-${ROS_DISTRO}-visualization-msgs \
    ros-${ROS_DISTRO}-ros2bag ros-${ROS_DISTRO}-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
RUN git init -q src/livox_ros_driver2 && cd src/livox_ros_driver2 \
    && git fetch --depth=1 https://github.com/SMBU-PolarBear-Robotics-Team/livox_ros_driver2.git "$LIVOX_REVISION" \
    && git checkout --detach "$LIVOX_REVISION" \
    && test -s Livox-SDK2/lib/arm64/liblivox_lidar_sdk_shared.so
COPY CMakeLists.txt package.xml src/batch_lio/
COPY src/ src/batch_lio/src/
COPY include/ src/batch_lio/include/
COPY config/ src/batch_lio/config/
COPY launch/ src/batch_lio/launch/
COPY rviz_cfg/ src/batch_lio/rviz_cfg/
COPY test/ src/batch_lio/test/
COPY scripts/ src/batch_lio/scripts/
RUN source "/opt/ros/$ROS_DISTRO/setup.bash" \
    && MAKEFLAGS="-j$JOBS" colcon build --executor sequential --cmake-args \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_CUDA_ARCHITECTURES="$CUDA_ARCH" \
        -DBATCH_LIO_ENABLE_CUDA=ON -DBUILD_TESTING=ON
COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/bin/bash", "/entrypoint.sh"]
CMD ["bash"]
