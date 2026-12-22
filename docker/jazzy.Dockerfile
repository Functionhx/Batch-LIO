FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive

# Build + runtime dependencies.
RUN apt-get update && apt-get install -y --no-install-recommends \
      libpcl-dev libeigen3-dev libgoogle-glog-dev libomp-dev \
      python3-pip python3-colcon-common-extensions python3-vcstool git \
      ros-jazzy-pcl-conversions ros-jazzy-tf2-ros ros-jazzy-tf2-eigen \
      ros-jazzy-visualization-msgs ros-jazzy-rviz2 \
    && rm -rf /var/lib/apt/lists/*

# rosbags (ROS1->ROS2 bag conversion). Jazzy = Python 3.12, so PEP 668 applies.
RUN pip3 install --break-system-packages rosbags pyyaml

WORKDIR /ws

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]

# Pin a ROS 2 driver that includes the SDK and exposes the CustomMsg type.
ARG LIVOX_COMMIT=524e14a1ec714e427bde729a8f869bb7acd8507d
RUN git init -q src/livox_ros_driver2 && cd src/livox_ros_driver2 \
    && git remote add origin https://github.com/SMBU-PolarBear-Robotics-Team/livox_ros_driver2.git \
    && for attempt in 1 2 3; do \
         git fetch --depth=1 origin "$LIVOX_COMMIT" && break; \
         sleep "$attempt"; \
       done \
    && git checkout --detach "$LIVOX_COMMIT"

COPY CMakeLists.txt package.xml src/batch_lio/
COPY src/ src/batch_lio/src/
COPY include/ src/batch_lio/include/
COPY config/ src/batch_lio/config/
COPY launch/ src/batch_lio/launch/
COPY rviz_cfg/ src/batch_lio/rviz_cfg/
COPY test/ src/batch_lio/test/
COPY scripts/ src/batch_lio/scripts/
SHELL ["/bin/bash", "-c"]
RUN source /opt/ros/jazzy/setup.bash \
    && MAKEFLAGS=-j3 colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && source install/setup.bash \
    && colcon test --packages-select batch_lio --return-code-on-test-failure --ctest-args -E test_test_smoke \
    && colcon test-result --verbose
