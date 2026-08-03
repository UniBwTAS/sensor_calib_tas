# A Sensor Calibration Framework for Precise Probabilistic Joint Calibration of Sensor Extrinsics and Camera Intrinsics with Georeferencing for Camera–LiDAR–Radar–GNSS Sensor Suites

**sensor\_calib\_tas** provides:

- A ROS-based calibration tool for the 6D joint calibration of cameras, LiDAR sensors, radar sensors, and GNSS-based navigation systems
- Joint estimation of the camera intrinsics within the same optimization
- An accompanying GUI for measurement recording, calibration, and verification
- ROS packages for detecting the calibration target using various sensors (including sparse and tilted LiDAR sensors and 4D high definition radar sensors)

**Author**: [Bianca Forkel](https://www.researchgate.net/profile/Bianca-Forkel)

<img alt="calibration_target" src=".github/images/calibration_target.jpg" />

## Branches

- `itsc2025`: original ROS 1 version from ITSC 2025.
- `iros2026`: extends the framework with GNSS-based navigation systems (IROS 2026). The same source tree builds for both ROS 1 (catkin) and ROS 2 (colcon). Partly LLM-assisted.
- `master`: active development branch. Additionally estimates the camera intrinsics jointly with the extrinsic calibration (IEEE Sensors Journal). Partly LLM-assisted.

## Citation

If you use this code, please cite the relevant paper(s).

The whole framework including the intrinsics extension — **IEEE Sensors Journal**:

- B. Forkel, P. Berthold, and M. Maehlisch, “Joint Probabilistic Calibration of Sensor Extrinsics and Camera Intrinsics with Georeferencing for Camera–LiDAR–Radar–GNSS Sensor Suites”, IEEE Sensors Journal, 2026.

```
@Article{Forkel2026_JointCalibrationIntrinsics,
  author  = {Bianca Forkel AND Philipp Berthold AND Mirko Maehlisch},
  journal = {IEEE Sensors Journal},
  title   = {{Joint Probabilistic Calibration of Sensor Extrinsics and Camera Intrinsics with Georeferencing for Camera--LiDAR--Radar--GNSS Sensor Suites}},
  year    = {2026},
  doi     = {10.1109/JSEN.2026.3755652}
}
```

The original framework — **ITSC 2025**:

- B. Forkel, P. Berthold, and M. Maehlisch, “An Extrinsic Sensor Calibration Framework for Precise Probabilistic Joint Calibration of Camera, LiDAR, and Radar”, in Proceedings of IEEE International Conference on Intelligent Transportation Systems (ITSC), 2025.

```
@InProceedings{Forkel2025_ExtrinsicCalibration,
  author    = {Bianca Forkel AND Philipp Berthold AND Mirko Maehlisch},
  booktitle = {Proceedings of IEEE International Conference on Intelligent Transportation Systems (ITSC)},
  title     = {{An Extrinsic Sensor Calibration Framework for Precise Probabilistic Joint Calibration of Camera, LiDAR, and Radar}},
  year      = {2025},
  pages     = {3538--3545},
  doi       = {10.1109/ITSC60802.2025.11423736}
}
```

The GNSS extension — **IROS 2026**:

- B. Forkel, P. Berthold, T. Luettel, and M. Maehlisch, “Probabilistic Joint Calibration of Camera, LiDAR, Radar, and GNSS-Based Navigation Systems for Georeferenced Sensor Extrinsics”, in Proceedings of IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), 2026.

```
@InProceedings{Forkel2026_ExtrinsicCalibrationGNSS,
  author    = {Bianca Forkel AND Philipp Berthold AND Thorsten Luettel AND Mirko Maehlisch},
  booktitle = {Proceedings of IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  title     = {{Probabilistic Joint Calibration of Camera, LiDAR, Radar, and GNSS-Based Navigation Systems for Georeferenced Sensor Extrinsics}},
  year      = {2026}
}
```

## Abstract

Fusing the data of multiple sensors of an automotive or robotic system requires accurate knowledge of their relative mounting poses and, for cameras, of the intrinsic parameters. We propose a framework that jointly calibrates the extrinsics of cameras, LiDAR sensors, radar sensors, and GNSS-based navigation systems together with the camera intrinsics. By probabilistically accounting for sensor- and dimension-specific measurement uncertainties and employing a multi-modal calibration target, it aligns all measurements in a single non-linear least-squares problem, yielding a maximum-likelihood estimate of all sensor and target poses and the camera intrinsics under the assumed measurement models. The joint estimation of the camera intrinsics not only eliminates the need for a separate intrinsic calibration, but also keeps intrinsic parameter errors from biasing the mounting poses. Our advanced calibration target combines visual markers for cameras and geometric features for LiDAR sensors with a radar Doppler simulator as an unambiguous and precise radar reference and multiple RTK-GNSS antennas for 6D target pose estimation by GNSS-based navigation systems. For the camera intrinsics, the LiDAR, radar, and GNSS observations of the multi-modal target supply metric scale, whereas additional observations of a handheld target provide image-plane coverage. Due to the GNSS measurements, all sensor poses can also be expressed in global coordinates, enabling georeferenced calibration and multi-platform alignment. The proposed approach is validated in real-world experiments, including comparisons against external references, ablation studies, and a covariance-based sensitivity analysis. Our calibration tool is released as an open-source ROS (1 and 2) package with graphical user interfaces.

## Calibration Target

Our calibration target builds upon that of [`velo2cam_calibration` v1.0](https://github.com/beltransen/velo2cam_calibration/tree/v1.0) and consists of the following parts:

<img width="32%" alt="hole_board" src=".github/images/hole_board.png"/> <img width="32%" alt="doppler_simulator" src=".github/images/doppler_simulator.jpg"/> <img width="32%" alt="gnss_box" src=".github/images/gnss_box.jpg"/>

- A board with holes for detection in the LiDAR point cloud (blue reference points) and AprilTags for detection in the camera image (red reference points).
  Our specific board is 1.2m x 0.8m in size. The holes have a diameter of 24cm, and their centers are offset by 15cm in x- and y-direction from the center of the calibration board. The AprilTags belong to the 36h11 family and are extended by checkerboard corners for improved detection (see [`apriltags_tas`](https://github.com/UniBwTAS/apriltags_tas)). The AprilTags have an edge length of 22.8cm (excluding the checkerboard corners). The colored numbers show the respective IDs of all reference points.
  However, the calibration board is highly configurable in the calibration tool, such that you can build your own version of it.
- A radar Doppler simulator (in our case [MDS 77 by Heicks](https://www.heicks.de/wp-content/uploads/2024/09/BA-MDS-77-V001799.04_EN.pdf)) mounted on the board/its stand.
- Three GNSS antennas (in our case ArduSimple [Calibrated Survey Tripleband GNSS Antennas](https://www.ardusimple.de/product/calibrated-survey-gnss-quadband-antenna-ip67/)) with [simpleRTK4 optimum (ZED-X20P)](https://www.ardusimple.de/product/simplertk4-optimum-zed-x20p) receivers mounted on the board stand. For communication, the target carries a Raspberry Pi with a WiFi antenna.

## Installation
Tested with Ubuntu 20.04 (ROS 1 Noetic) and Ubuntu 24.04 (ROS 2 Jazzy).

Since the data of all sensors to be calibrated must be available in ROS, we assume an existing ROS installation.

### ROS 1

Inside the `src` directory of your catkin workspace, clone this repository:

```bash
git clone https://github.com/UniBwTAS/sensor_calib_tas.git
cd sensor_calib_tas
git submodule update --init # Get git submodule apriltags_tas
git lfs pull  # Get demo files from git lfs
```

Get some dependencies from github:
```bash
cd ..
git clone https://github.com/catkin/catkin_simple.git
git clone https://github.com/ethz-asl/eigen_catkin.git
git clone https://github.com/UniBwTAS/tas_radar.git
```

Install system-wide dependencies:
```bash
sudo apt install libceres-dev=1.14.0-4ubuntu1.1 libgeographic-dev
```

Install remaining dependencies using rosdep and ensure you are building in release mode:
```bash
rosdep install --from-paths . --ignore-src -r -y
catkin config --profile default --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

Build the required packages:
```
catkin build extrinsic_sensor_calib apriltags_tas lidar_reference_point_detection radar_target_detection gnss_relative_measurement rqt_sensor_calib
```

### ROS 2

Inside the `src` directory of your colcon workspace, clone this repository:

```bash
git clone https://github.com/UniBwTAS/sensor_calib_tas.git
cd sensor_calib_tas
git submodule update --init # Get git submodule apriltags_tas
git lfs pull  # Get demo files from git lfs
```

Get the `radar_msgs` definitions used by `radar_target_detection`:
```bash
cd ..
git clone https://github.com/UniBwTAS/tas_radar.git
```

Install system-wide dependencies
```bash
sudo apt install libceres-dev libboost-serialization-dev libyaml-cpp-dev libgeographiclib-dev
```

Install remaining dependencies using rosdep
```bash
cd ../..
rosdep install --from-paths src --ignore-src -r -y
```

Build with colcon (release mode):
```
colcon build --packages-up-to extrinsic_sensor_calib apriltags_tas \
    lidar_reference_point_detection radar_target_detection gnss_relative_measurement rqt_sensor_calib \
    --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
```

## Demo

You can try the calibration tool on demo data using the provided demo launch file:
```bash
# ROS 1
roslaunch extrinsic_sensor_calib demo.launch

# ROS 2
ros2 launch extrinsic_sensor_calib demo.launch.xml
```
This command plays a rosbag and starts the calibration tool together with its GUI inside *rqt* as well as *rviz*. Note that this demo recording contains camera, LiDAR and radar data only and does not include GNSS measurements.

### Steps to explore a typical calibration workflow

1. **Load prerecorded measurements**
In the *rqt* GUI, click on the open file symbol (top right corner of the *Extrinsic Sensor Calib* plugin) and load `demo/measurements_mucar3.bin`

2. **Inspect individual measurements**
In the *Measurements* tab, use the drop down menu to browse through the single measurements.
The debug images in *rqt* and the markers in *rviz* then show
- the selected measurement (yellow), and
- the predicted measurement based on the estimated board pose (green).
Visualize all recorded board poses by enabling all *TF frames* in *rviz* or the option `show_all_measurements` in *Dynamic Reconfigure* (to visualize all detected marker corners in the debug camera images).

3. **View detection results in recorded scene**
The live outputs of the calibration target detection algorithms appear as
- red markers in *rviz* (LiDAR, radar)
- colored boxes in the debug images of the AprilTag detector (camera)

4. **Add new measurement**
Click **Measure new board pose** in the *rqt* GUI to add a new measurement from the current detections. To average multiple detections of the same board pose, click **Amend to last board pose** repeatedly.

5. **Run the calibration**
Click **Solve** to perform the calibration.
After solving, the poses in the tabs *Sensor Poses* and *Board Poses* change, and the RMSE values in the *Verification* tab should decrease. The green predicted measurements should have moved closer to the yellow observed measurements. Inspecting the *tf* frames in *rviz*, for every sensor, the `_calibrated` frame now differs from the original sensor frame.

6. **Preview the optimized poses**
Click **Preview** to publish the optimized sensor poses to *tf*. *rviz* will then use the updated poses to visualize the sensor data (including the projection of markers or point clouds into images).

7. **Get calibrated sensor poses**
In the *Sensor Poses* tab, right-click on any sensor to copy the calibrated pose to the clipboard.

8. **Configure optimization**
Reset individual sensor or board poses by right-clicking on their entry, or reset everything using the **Reset** button.
Exclude single measurement residuals, sensor poses (translation and/or rotation), or board poses from the optimization using the checkboxes in the respective tabs.

9. **Save everything to file**
Click the disk icon in the top right corner of the *Extrinsic Sensor Calib* GUI to save all measurements and poses to a binary file. You can later resume your calibration by loading this file into the GUI.
It is also possible to combine measurements from multiple recordings by loading one file after another.

10. **Explore the GUI**
Hover over the buttons and tabs in the GUI to see tooltips describing their functionality. Find some more debug options and configuration parameters for the reference point detectors in *Dynamic Reconfigure*.

## GUI

<img alt="rqt" src=".github/images/rqt.jpg" />
<img alt="rviz" src=".github/images/rviz.png" />

### Foxglove / Lichtblick panel

The calibration can also be driven from a panel inside [Foxglove Studio](https://foxglove.dev/) or [Lichtblick](https://github.com/lichtblick-suite/lichtblick) instead of *rqt*. An extension containing that panel can be found in [`foxglove_panel/`](foxglove_panel/).

<img alt="foxglove" src=".github/images/foxglove.jpg" />

Build the extension:

```bash
cd foxglove_panel
npm install
npm run package       # → unibwtas.extrinsic_sensor_calib-<version>.foxe
```

Then drag the `.foxe` onto Foxglove/Lichtblick (or run `npm run local-install`) and add the panel via *Add panel → Extrinsic Sensor Calib (TAS)*. A layout for the demo is provided in [`foxglove_panel/extrinsic_sensor_calib_layout.json`](foxglove_panel/extrinsic_sensor_calib_layout.json) — import it via *Layout → Import from file*.

The viewer connects to ROS through a `foxglove_bridge`:
```bash
sudo apt install ros-$ROS_DISTRO-foxglove-bridge

# ROS 1
roslaunch foxglove_bridge foxglove_bridge.launch

# ROS 2
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```
The default bridge launch already includes the required `parameters`, `parametersSubscribe`, and `services` capabilities — if you run a custom bridge configuration, make sure they stay enabled.

## Camera Intrinsics

Beyond the extrinsic calibration, the tool jointly estimates the intrinsic parameters of the cameras (`plumb_bob` or `rational_polynomial` model) in the same optimization. No prior intrinsic calibration is required: the intrinsics are initialized from `camera_info` if available, or trivially from the configured field of view at the first measurement. To enable image-plane coverage and close-range observations, we use an additional, handheld calibration target. Snapshots of it complement the observations of the static calibration target, which supply the metric scale.

<img width="40%" alt="handheld_target" src=".github/images/handheld_board.jpg"/>

Our handheld target is a rigid board with a dense AprilTag grid: 8x13 tags of the 36h11 family on a 0.8m x 0.5m aluminum composite board. Like the main calibration target, it is fully configurable in the board configuration, so any rigid AprilTag arrangement works.

To record snapshots, enable *Start auto-capture* in the *Intrinsics* tab and move the board through the field of view of the cameras.

Moreover, the *Intrinsics* tab of the GUI lets you

- select the camera model and choose per camera whether K and D are optimized,
- inspect the current intrinsics with their sigmas (after *Compute uncertainties*),
- copy the intrinsics or reset them via right click, and
- export `camera_info` yaml files for all calibrated cameras with *Write yaml*.

While *Preview* is active, the tool additionally publishes the rectified live image of every camera on `<camera_topic>/calibrated/image` together with a matching `camera_info`. Combined with the previewed sensor poses on *tf*, this allows projecting the LiDAR point cloud into the rectified camera image, for example in an *rviz* camera display, to check the calibration.

## Package Structure

This repository contains seven ROS packages:
- `extrinsic_sensor_calib`: Main calibration tool
- `rqt_sensor_calib`: Calibration GUI as rqt plugin
- `apriltag_detection`: Detects AprilTags in camera images, see [original repository](https://github.com/UniBwTAS/apriltags_tas)
- `lidar_reference_point_detection`: Detects hole board in LiDAR point cloud
- `radar_target_detection`: Detects Doppler simulator in radar detections
- `gnss_relative_measurement`: Converts the absolute positions of the GNSS antennas mounted on the calibration target into measurements relative to the vehicle's GNSS-based navigation system
- `sensor_calib_msgs`: ROS messages for detected reference points and for communication with the GUI

You can easily add your own detection algorithms tailored for your custom calibration target or your specific sensor by publishing the corresponding messages from sensor_calib_msgs and configuring the topic in the launch file.

## Sensor Setup Configuration

To configure your own sensor setup:

1. **Sensor list.** Create a YAML file (e.g. `extrinsic_sensor_calib/config/sensor_config_<vehicle>.yaml`) listing all sensors to be calibrated. Specify
   - `reference_frame` (frame id of the sensor to calibrate all other sensors to, or a global coordinate frame, see below)
   - `cameras` with `frame_id`, `detector_topic`, `rectified` (true/false), `sigma` (expected measurement noise in pixels). Optional for the intrinsics calibration: `fov_deg` or `focal_length_mm` and `pixel_size_um` (datasheet values for the trivial initialization), `camera_topic` (base topic of the camera, default `/<frame_id>`), `yaml_file` (the camera_info yaml file updated by *Write yaml*, relative to the directory chosen in the GUI or to the `yaml_dir` parameter), and `image_topic` (image stream used for the calibrated preview, default `<camera_topic>/image_color`)
   - `lidars` with `frame_id`, `detector_topic`, `sigma_x`, `sigma_y`, `sigma_z`
   - `radars` with `frame_id`, `detector_topic`, `sigma_range`, `sigma_azimuth`, `sigma_elevation`
   - `gnss` with `frame_id`, `detector_topic`, `sigma_x`, `sigma_y`, `sigma_z`

   Example (`sensor_config_mucar3.yaml`):
   ```yaml
   reference_frame: sensor/lidar/vls128_roof

   lidars:
     - frame_id: sensor/lidar/vls128_roof
       detector_topic: /sensor_calib/hole_pattern_detector_vls128/detections
       sigma_x: 0.01
       sigma_y: 0.01
       sigma_z: 0.01

   cameras:
     - frame_id: sensor/camera/surround/front
       detector_topic: /sensor_calib/apriltag_detector_surround_front/detections
       rectified: true
       sigma: 0.2

   radars:
     - frame_id: sensor/radar/umrr/32
       detector_topic: /sensor_calib/doppler_simulator_detector_umrr/umrr_32
       sigma_range: 0.1
       sigma_azimuth: 0.5
       sigma_elevation: 9.0

   gnss:
     - frame_id: sensor/ins/oxts
       detector_topic: /sensor_calib/relative_gnss_measurement_oxts/positions
       sigma_x: 0.01
       sigma_y: 0.01
       sigma_z: 0.02
   ```

   **Georeferenced calibration.** To georeference the calibration, add the GNSS receivers of the calibration board as one additional `gnss` sensor whose `frame_id` is `local_utm`, a UTM frame shifted by a local origin. Launch the `navsat_to_local_utm` node (`launch/ros1/gnss_absolute_measurement.launch` or `launch/ros2/gnss_absolute_measurement.launch.xml`) to obtain the corresponding measurements:

   ```yaml
   gnss:
     - frame_id: local_utm
       detector_topic: /sensor_calib/absolute_gnss_measurement/positions
       sigma_x: 0.01
       sigma_y: 0.01
       sigma_z: 0.02
   ```

   The transformation to the global frame is estimated jointly with the sensor poses, and the GUIs offer *UTM coordinates* and *WGS84* views and copy options that express every sensor pose in absolute UTM coordinates or in latitude, longitude, and altitude (yaw referring to grid north or true north, respectively). Altitudes are ellipsoidal heights as in `NavSatFix`; set the `geoid_height` launch argument to obtain orthometric heights. If georeferenced pose uncertainties are needed, the global frame can directly serve as the reference frame (`reference_frame: local_utm`).

2. **Launch file.** Create a launch file based on `extrinsic_sensor_calib/launch/ros1/calibrate_mucar3.launch` (or `launch/ros2/calibrate_mucar3.launch.xml`):

   Launch one reference point detector per camera and LiDAR sensor, as well as one reference point detector for all radar sensors. Specify sensor names, input data topics (for cameras: without last `/image`), and, for every camera, suffix of the image topic to use, e.g., `raw`, `mono`, `color`, `rect_mono`, `rect_color`. For the LiDAR sensor, specify a ROI to which the point cloud is cropped. It can be adapted during runtime using *Dynamic Reconfigure*.

   **GNSS.** For each GNSS-based navigation system, additionally launch one `gnss_relative_measurement` detector (`launch/ros1/gnss_relative_measurement.launch` or `launch/ros2/gnss_relative_measurement.launch.xml`). It converts the absolute positions of the GNSS antennas on the board (read from `board_config`) into measurements relative to the navigation system, whose own position (`fix_topic`) and orientation (`orientation_topic`) you pass as the reference pose.

   For each GNSS antenna, the detector expects a `sensor_msgs/NavSatFix` (a high-precision RTK fix) on `<gnss_measurements_topic>/antenna_<id>`, with `id` taken from the `gnss_antennas` entries in `board_config`. How you receive these fixes is up to your hardware — note that the board receivers need the same RTK correction data (e.g., RTCMv3 in our case) as the navigation system being calibrated, so both deliver a consistent RTK solution.

   In our case, the GNSS receivers on the board are each configured to output their high-precision position message (`UBX-NAV-HPPOSLLH`) over serial, and a Raspberry Pi on the target forwards each receiver's serial stream over TCP to the vehicle computer. There, `gnss_receivers_board.launch` starts, per receiver, an [`ethernet_bridge`](https://github.com/UniBwTAS/ethernet_bridge) (TCP client) that bridges the receiver's raw stream to ROS — publishing the raw UBX and feeding the RTCM correction stream back over TCP — followed by the `parser` node from the separate [`ublox_driver`](https://github.com/UniBwTAS/ublox_driver) package that converts the UBX into the `NavSatFix` on the right topic.

   The detector also expects the navigation system's orientation as a `geometry_msgs/QuaternionStamped` on `orientation_topic`. If the orientation is stable while the vehicle is stationary, feed it directly; if it drifts at standstill (as many INS do), feed an orientation that is *frozen at the moment the vehicle stops* instead. Detecting standstill and freezing the orientation has to be implemented vehicle-specifically — we, for example, derive standstill from the production-vehicle sensors (wheel speeds and ESP yaw rate). Start that standstill detector **before** the vehicle comes to a halt (e.g. already during the approach to the calibration site).

   **ROS 1**:
   ```xml
   <!-- Load board config -->
   <rosparam command="load" file="$(find extrinsic_sensor_calib)/config/board_config.yaml" ns="sensor_calib/board_config"/>

   <!-- AprilTag detectors -->
   <include file="$(find extrinsic_sensor_calib)/launch/ros1/camera_apriltag_detection.launch">
     <arg name="name" value="surround_front"/>
     <arg name="topic" value="/sensor/camera/surround/front"/>
     <arg name="color_mode" value="rect_color"/>
   </include>

   <!-- LiDAR hole detector -->
   <include file="$(find extrinsic_sensor_calib)/launch/ros1/lidar_hole_pattern_detection.launch">
     <arg name="name" value="vls128"/>
     <arg name="topic" value="/sensor/lidar/vls128_roof/velodyne_points"/>
     <arg name="min_x" value="5"/>
     <arg name="max_x" value="20"/>
     <arg name="min_y" value="-10"/>
     <arg name="max_y" value="10"/>
     <arg name="min_z" value="-2"/>
     <arg name="max_z" value="3"/>
   </include>

   <!-- Radar target detector -->
   <include file="$(find extrinsic_sensor_calib)/launch/ros1/radar_doppler_simulator_detection.launch">
     <arg name="name" value="umrr"/>
     <arg name="topic" value="/sensor/radar/umrr/detections"/>
   </include>

   <!-- GNSS relative position measurement: One per GNSS/INS -->
   <include file="$(find extrinsic_sensor_calib)/launch/ros1/gnss_relative_measurement.launch">
     <arg name="name" value="oxts"/>
     <arg name="fix_topic" value="/sensor/ins/oxts_rt3000/gps/fix"/>
     <arg name="orientation_topic" value="/localization/oxts_rt3000/standstill_orientation"/>
   </include>

   <!-- Calibration node: loads the sensor list from the YAML above -->
   <node pkg="extrinsic_sensor_calib" type="extrinsic_sensor_calib" name="extrinsic_sensor_calib" ns="sensor_calib" output="screen">
     <remap from="~board_config/boards" to="/sensor_calib/board_config/boards"/>
     <rosparam command="load" file="$(find extrinsic_sensor_calib)/config/sensor_config_<vehicle>.yaml"/>
   </node>

   <!-- Visualization -->
   <node type="rviz" name="rviz" pkg="rviz" args="-d $(find extrinsic_sensor_calib)/config/extrinsic_sensor_calib.rviz" ns="sensor_calib"/>
   <node type="rqt_gui" name="rqt_gui" pkg="rqt_gui" args="--perspective-file $(find extrinsic_sensor_calib)/config/extrinsic_sensor_calib.perspective" ns="sensor_calib"/>
   ```

   **ROS 2** (analogous, with `find-pkg-share` for resource lookup; sensor list and board config are passed as file path parameters to the node — the node reads them itself, instead of preloading the YAMLs as ROS parameters):
   ```xml
   <include file="$(find-pkg-share extrinsic_sensor_calib)/launch/ros2/camera_apriltag_detection.launch.xml">
     <arg name="name" value="surround_front"/>
     <arg name="topic" value="/sensor/camera/surround/front"/>
     <arg name="color_mode" value="rect_color"/>
   </include>
   <!-- ...lidar/radar/gnss detector includes analogous to ROS 1... -->

   <!-- Calibration node -->
   <node pkg="extrinsic_sensor_calib" exec="extrinsic_sensor_calib_node_ros2" name="extrinsic_sensor_calib" namespace="sensor_calib" output="screen">
     <param name="sensor_config_file" value="$(find-pkg-share extrinsic_sensor_calib)/config/sensor_config_<vehicle>.yaml"/>
     <param name="board_config_file" value="$(find-pkg-share extrinsic_sensor_calib)/config/board_config.yaml"/>
     <param from="$(find-pkg-share extrinsic_sensor_calib)/config/parameter_config_ros2.yaml"/>
   </node>
   ```

## Custom Calibration Target Configuration

To configure a custom calibration target, modify `extrinsic_sensor_calib/config/board_config.yaml`.
For each calibration target add:
- name
- width
- height
- layout (AprilTags, if applicable) with id, size, x, y, z, (qx, qy, qz, qw)
- lidar_reference_points (if applicable) with id, radius, x, y, z
- radar_targets (if applicable) with id, speed, x, y, z
- gnss_antennas (if applicable) with id, x, y, z, size
- handheld (optional, default false): marks the board as a handheld target for the camera intrinsics calibration. Its pose is estimated separately for every snapshot, and *Start auto-capture* records snapshots of it automatically.

We assume the origin of the board coordinate system in its center, with the x axis pointing right, the y axis pointing up, and the z axis pointing towards the vehicle.

```yaml
boards:
  [
    {
      name: 'hole_board',
      width: 1.2,
      height: 0.8,
      layout: # AprilTags
        [
          { id: 200, size: 0.228, x: -0.458, y: +0.258, z: 0.0 },
          { id: 201, size: 0.228, x: +0.458, y: +0.257, z: 0.0 },
          { id: 202, size: 0.228, x: -0.458, y: -0.256, z: 0.0 },
          { id: 203, size: 0.228, x: +0.458, y: -0.256, z: 0.0 },
        ],
      lidar_reference_points:
        [
          { id: 0, radius: 0.12, x: -0.15, y: +0.15, z: 0.0 }, # top_left
          { id: 1, radius: 0.12, x: +0.15, y: +0.15, z: 0.0 }, # top_right
          { id: 2, radius: 0.12, x: +0.15, y: -0.15, z: 0.0 }, # bot_right
          { id: 3, radius: 0.12, x: -0.15, y: -0.15, z: 0.0 }, # bot_left
        ],
      radar_targets:
        [
          { id: -2000, speed: 4.18, x: 0.009, y: -1.169, z: -0.1144 } # id = rpm of doppler simulator
        ],
      gnss_antennas: # id = tcp port of the receiver
        [
          { id: 6501, x: -0.60, y: 0.67, z: -0.158, size: 0.152 }, # top_left
          { id: 6502, x: 0.61, y: 0.6645, z: -0.1615, size: 0.152 }, # top_right
          { id: 6503, x: -0.0235, y: -0.759, z: -0.071, size: 0.152 }, # bot
        ]
    },
    {
      name: 'april_grid',
      width: 0.8,
      height: 0.5,
      handheld: true, # camera intrinsics target
      layout: # AprilTags
        [
          { id: 250, size: 0.045, x: 0.00, y: 0.00, z: 0.0 },
          { id: 251, size: 0.045, x: 0.06, y: 0.00, z: 0.0 },
          # ...
        ],
    },
  ]
```
