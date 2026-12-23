# sensor_calib_tas (branch iros2026) - headless replication image, ROS 2 Jazzy, CPU only.
#
# Build (the 235 MB demo measurement file is fetched from the repository's Git LFS store):
#   docker build -t sensor-calib:demo .
#
# Default demo (real demo measurements + synthetic GNSS, about 1 minute):
#   docker run --rm sensor-calib:demo
#
# With the live detectors as well (needs the 1.1 GB demo recording: git lfs pull -I "demo/calibrate_mucar3/*"):
#   docker run --rm -v "$PWD/demo/calibrate_mucar3:/bag:ro" sensor-calib:demo
FROM ros:jazzy-ros-base

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      curl libceres-dev libboost-serialization-dev libyaml-cpp-dev libgeographiclib-dev \
      libeigen3-dev libopencv-dev python3-scipy

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-jazzy-cv-bridge ros-jazzy-image-geometry ros-jazzy-image-transport \
      ros-jazzy-visualization-msgs ros-jazzy-tf2-eigen ros-jazzy-tf2-ros \
      ros-jazzy-eigen3-cmake-module ros-jazzy-pcl-conversions ros-jazzy-rosbag2-storage-default-plugins \
 && rm -rf /var/lib/apt/lists/*

# Demo measurements (real camera, LiDAR and radar data of the authors; Git LFS object of the repository)
ARG LFS=https://media.githubusercontent.com/media/UniBwTAS/sensor_calib_tas/iros2026
RUN mkdir -p /data \
 && curl -fL --retry 10 --retry-all-errors -C - -o /data/measurements_mucar3.bin \
      "$LFS/demo/measurements_mucar3.bin" \
 && echo "afa89d5c6f16c38aadf8ad88353f88cf36783dd61166c646c5e72608a1109df1  /data/measurements_mucar3.bin" \
      | sha256sum -c -

# Dependencies from source, pinned: the submodule commit of branch iros2026, and tas_radar branch rosx.
# (The README clones the default branch of tas_radar; its radar_msgs has no <build_type>, so colcon builds it
# as a catkin package, it is missing from AMENT_PREFIX_PATH and "ros2 bag play" drops the radar topic.)
WORKDIR /ws/src
ARG APRILTAGS_COMMIT=62ddabc026a14d4056cd84f480bc2d82fc1fa96b
ARG TAS_RADAR_COMMIT=ac73d0a014c22143193b2c3b05de5d4ad9bc0d39
RUN git clone -b rosx https://github.com/UniBwTAS/tas_radar.git \
 && git -C tas_radar checkout -q "$TAS_RADAR_COMMIT" \
 && git clone -b rosx https://github.com/UniBwTAS/apriltags_tas.git \
 && git -C apriltags_tas checkout -q "$APRILTAGS_COMMIT"

COPY extrinsic_sensor_calib sensor_calib_tas/extrinsic_sensor_calib
COPY gnss_relative_measurement sensor_calib_tas/gnss_relative_measurement
COPY lidar_reference_point_detection sensor_calib_tas/lidar_reference_point_detection
COPY radar_target_detection sensor_calib_tas/radar_target_detection
COPY sensor_calib_msgs sensor_calib_tas/sensor_calib_msgs
# extrinsic_sensor_calib installs ../demo; the recordings stay outside the image
RUN mkdir -p sensor_calib_tas/demo

WORKDIR /ws
# Same command as the README, without rqt_sensor_calib (GUI only)
RUN . /opt/ros/jazzy/setup.sh \
 && MAKEFLAGS="-j${JOBS}" colcon build --executor sequential \
      --packages-up-to extrinsic_sensor_calib apriltags_tas lidar_reference_point_detection \
      radar_target_detection gnss_relative_measurement \
      --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo

# Synthetic GNSS experiment, linked against the upstream cores
COPY docker/gnss_sim /ws/gnss_sim
RUN . /opt/ros/jazzy/setup.sh && . /ws/install/setup.sh \
 && cmake -S /ws/gnss_sim -B /ws/gnss_sim/build -DCMAKE_BUILD_TYPE=Release \
 && cmake --build /ws/gnss_sim/build -j "${JOBS}"

COPY docker/demo /demo
RUN useradd -m demo && mkdir -p /out && chown demo:demo /out
USER demo
ENV OUT_DIR=/out ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1
CMD ["bash", "/demo/run_demo.sh"]
