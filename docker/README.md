# Batch-LIO on ROS 2 Jazzy

[中文首页](../README.md) · [English overview](../README.en.md) · [15-second demo](../docs/assets/batch-lio.mp4)

## Build the image

From the repository root on an x86_64 Linux machine with Docker, run the following command.

```bash
docker build -f docker/jazzy.Dockerfile -t batch-lio:jazzy .
```

The Ubuntu 24.04 image includes RViz2, a [pinned ROS 2 Livox driver](https://github.com/SMBU-PolarBear-Robotics-Team/livox_ros_driver2/tree/524e14a1ec714e427bde729a8f869bb7acd8507d) with its SDK, and the source tree under `/ws/src/batch_lio`. The build compiles both packages and runs the de-skew unit tests. Bag data stays on the host.

## Check a recording

Choose a ROS 2 bag directory containing `metadata.yaml` and its storage files. The Avia demo expects `/livox/lidar` of type `livox_ros_driver2/msg/CustomMsg` and `/livox/imu` of type `sensor_msgs/msg/Imu`. It ignores camera topics. With a ROS 1 Livox Avia bag, first use the [conversion script](../scripts/convert_bag.py).

```bash
BAG="$HOME/batch_lio_ws/bags/quick-shack"
docker run --rm --network none -v "$BAG:/bag:ro" batch-lio:jazzy ros2 bag info /bag
docker run --rm --network none -v "$BAG:/bag:ro" -e BATCH_LIO_BAG=/bag \
  batch-lio:jazzy bash -c 'colcon test --packages-select batch_lio --return-code-on-test-failure && colcon test-result --verbose'
```

The replay test waits for five finite poses with increasing timestamps, registered points and a bounded path. It stops after the checks pass. An explicitly supplied invalid bag path fails the test. Without a bag or an explicit path, the replay test reports a skip.

## Run the whole recording

The container starts in `/ws` with both ROS and the workspace sourced. Start an interactive session and run the mapper in the background.

```bash
docker run -it --rm --network none -v "$BAG:/bag:ro" batch-lio:jazzy
```

Inside that session, run the following commands.

```bash
ros2 launch batch_lio mapping_avia.launch.py rviz:=false &
mapper=$!
sleep 2
ros2 bag play /bag --topics /livox/lidar /livox/imu
kill -INT "$mapper"
wait "$mapper"
```

On a desktop with a configured display connection, omit `rviz:=false` to see the registered cloud, path and current pose in the `camera_init` frame. A headless Docker session has no display by default. For a native desktop walkthrough see the [Humble instructions](../README.en.md#quick-start).

## Develop against a local checkout

To pick up source changes, rebuild the image or mount the checkout over the package and rebuild inside a disposable container. Use a writable copy if you enable runtime file logging.

```bash
docker run --rm --network none -v "$PWD:/ws/src/batch_lio:ro" \
  -v "$BAG:/bag:ro" -e BATCH_LIO_BAG=/bag batch-lio:jazzy bash -c '
    colcon build --symlink-install --packages-select batch_lio &&
    source install/setup.bash &&
    colcon test --packages-select batch_lio --return-code-on-test-failure &&
    colcon test-result --verbose'
```

## Outdoor demo view

For the wide shot in [the outdoor demo](../docs/assets/batch-lio.mp4), use the following launch command in a graphical ROS session.

```bash
ros2 launch batch_lio mapping_avia.launch.py \
  rviz_config:="$(ros2 pkg prefix --share batch_lio)/rviz_cfg/outdoor_run.rviz"
```

The preset centers the view on the passage and keeps 45 seconds of registered scans visible. The default view keeps 3 seconds and works better for close-up inspection. The movie uses an offline camera move over the accumulated `/cloud_registered` points with the time-aligned `/aft_mapped_to_init` trajectory overlaid. Neither raw bags nor camera images are distributed with the repository.

![Outdoor replay in RViz2 on Jazzy with the wide view selected](../docs/assets/rviz-outdoor.png)
