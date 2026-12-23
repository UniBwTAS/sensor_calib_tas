---
venue: IROS
year: 2026
repo: UniBwTAS__sensor_calib_tas
url: https://github.com/UniBwTAS/sensor_calib_tas
commit: 9601442 (branch iros2026)
paper: "Probabilistic Joint Calibration of Camera, LiDAR, Radar, and GNSS-Based Navigation Systems for Georeferenced Sensor Extrinsics"
languages: C++, Python
ros: ROS 2 Jazzy (the same tree also builds for ROS 1 Noetic, not tried)
upstream_docker: none
replication_files: Dockerfile, docker/demo/run_demo.sh, docker/demo/calib_demo.py, docker/demo/headless.launch.xml, docker/gnss_sim/CMakeLists.txt, docker/gnss_sim/gnss_sim.cpp
base_image: ros:jazzy-ros-base
gpu_required: "no"
data: "authors' demo from the repository's Git LFS: 21 recorded target poses (235 MB) and a 5 s recording (1.1 GB), camera/LiDAR/radar only; GNSS measurements synthetic (own), because none are published"
demo: "A: load the authors' measurements, Reset, Solve; B: simulated RTK antennas added to the real measurements, 20 noise seeds; C: live detectors on the demo recording, new target pose measured and verified"
run_command: "docker build --build-arg JOBS=3 -t osrr/unibwtas__sensor_calib_tas:demo . && docker run --rm -v <bag>:/bag:ro osrr/unibwtas__sensor_calib_tas:demo"
result: partial
result_detail: "demo prints FAIL against the criterion set beforehand; A: joint solve of the authors' 21 poses converges, RMSE front camera 3.19 to 0.68 px, right camera 20.3 to 1.82 px, LiDAR 2.08 cm, but the reference taken from the README screenshot turned out to be the uncalibrated poses, so no reference result exists; B: synthetic GNSS, INS pose recovered to 13.9 mm / 0.10 deg on average (max 29.2 mm / 0.209 deg, 19 of 20 seeds within 3 cm and 0.2 deg); C: live detection and verification pass in 2 of 2 runs (0.7-0.8 px, 1.1-1.2 px, 1.0-1.1 cm); full paper not public and no GNSS data released, so no paper number was compared"
fixes: "tas_radar branch rosx instead of the default branch (its radar_msgs is built as a catkin package under colcon and ros2 bag play drops the radar topic); headless client in place of rqt and rviz2; GNSS data simulated"
image_size: 5.5 GB
build_minutes: 10
work_minutes: 50
date: "2026-12-22"
---

## Summary

The calibration tool of branch `iros2026` was built for ROS 2 Jazzy and run without its GUI. On the authors' recorded
camera, LiDAR and radar measurements the joint optimisation converges, and the detectors work live on the demo recording.
The paper's new part, GNSS, could only be run on **synthetic** antenna positions, because the repository says itself that
the demo has no GNSS data. There the INS pose and the georeferenced LiDAR pose are recovered to about 1.4 cm and 0.1 deg.

The result is partial: **no number of the paper was compared**. The IROS 2026 and ITSC 2025 papers are closed access, no
preprint was found, and only their abstracts were read (they contain no figures). The journal version (IEEE Sensors
Journal, CC BY) is open, but IEEE Xplore did not serve it to a script. The demo also prints `FAIL` against the
criterion written before the first run; the reasons are below.

## Repository

- `iros2026` (9601442) was used: the README names it as the IROS 2026 version, which adds GNSS. `itsc2025` has no GNSS;
  `master` (6e4d534) is the later journal version, with camera intrinsics and uncertainties. The bundled measurement file is the same
  LFS object in `iros2026` and `master`.
- `iros2026` has no computation of standard deviations; that (`core/covariance.*`) exists only in `master`.
- No issues or pull requests, open or closed.
- `standstill_orientation_freezer` needs the unpublished package `vehicle_msgs`; upstream's CMake skips it.

## Steps

1. Read the README, the calibration core, the GNSS nodes, and searched for the papers (Crossref, OpenAlex, Semantic
   Scholar, arXiv, web).
2. **Pass criterion, written before the first build**. The only published
   poses for the demo data seemed to be the table in the GUI screenshot `.github/images/rqt.jpg`.
   - A1: Reset, Solve: CONVERGENCE, and no overall RMSE larger than before Solve.
   - A2: cameras within 5 mm and 0.05 deg of the screenshot, radars within 20 mm and 0.2 deg.
   - B: in each of 20 seeds, INS pose and LiDAR pose in UTM within 3 cm and 0.2 deg of the simulated truth.
   - C: both cameras 4 tags, LiDAR 4 holes, one radar the target; after Verify the new pose has at most 2 px and 3 cm RMSE.
3. Built with at most 3 jobs; all containers ran with `--cpus=3` and without GPU.
4. First run: part A gave FAIL, and the demo script hung because background jobs ignore SIGINT. Fixed in the script.
5. Second run: part C timed out, `Ignoring a topic '/sensor/radar/umrr/detections', reason: package 'radar_msgs'
   not found`. The README clones the default branch of `tas_radar`; its `radar_msgs/package.xml` has no `<build_type>`, colcon treats it as
   catkin, and it is missing from the ament path. Branch `rosx` (ac73d0a) declares it and works.
6. Runs 3 to 5: part C FAIL caused by the replication's own script (it read the answer too early, and the node of part A was still
   running and took the requests). Fixed with process groups. The criterion was not changed.
7. Runs 6 and 7 with the final image: parts A and B give the same numbers as in runs 3 to 5, part C passes twice.

## Result

| Part A, 21 real target poses | before Solve | after Solve |
| --- | --- | --- |
| camera front (248 corners) | 3.191 px | 0.679 px |
| camera right (200 corners) | 20.285 px | 1.818 px |
| LiDAR (80 holes) | 0.000 cm | 2.084 cm |
| radar 32 (20 detections) | 29.694 cm | 38.985 cm |
| radar 35 (7 detections) | 14.090 cm | 10.142 cm |
| cost | 1 060 391 | 9 893 (CONVERGENCE) |

- **A1 fails** for LiDAR and radar 32. The LiDAR value is 0 before Solve because the target poses are initialised from the LiDAR itself, so
  this condition could not be met: the criterion was badly chosen, and it is reported as failed.
- **A2 fails**: 93 mm / 0.59 deg (front), 214 mm / 2.25 deg (right), 112 mm / 4.16 deg (radar 32), 495 mm / 3.29 deg (radar 35).
  The poses stored in the file, *before* Solve, match the screenshot to under 1 mm and 0.001 deg. The screenshot therefore
  shows the uncalibrated poses and is not a reference result.
- Radar RMSE is a 3D distance that includes elevation (sigma 9 deg), so tens of centimetres are expected at these ranges.
- The right camera is worst in target poses 000 (6.45 px) and 012 (3.98 px), against the configured sigma of 0.2 px. Is this lens
  distortion near the image edge? Not confirmed.
- Even against odd target poses (information only): front camera 48 mm / 0.22 deg, right camera 68 mm / 0.19 deg; radar 32 height differs
  by 1.33 m, radar 35 by 0.15 m. With about 10 poses per half, the radar height is hardly observable.

| Part B, **synthetic GNSS**, 20 seeds | mean | std | max |
| --- | --- | --- | --- |
| INS pose in the LiDAR frame, translation | 13.9 mm | 8.5 mm | 29.2 mm |
| INS pose in the LiDAR frame, rotation | 0.101 deg | 0.054 deg | 0.209 deg |
| LiDAR pose in UTM, translation | 12.3 mm | 7.3 mm | 26.5 mm |
| LiDAR pose in UTM, rotation | 0.101 deg | 0.054 deg | 0.210 deg |

**B fails** narrowly: seed 15 has 0.209 and 0.210 deg against the limit of 0.2 deg; the other 19 seeds are inside.

| Part C, live recording | run 6 | run 7 |
| --- | --- | --- |
| camera front | 0.705 px | 0.838 px |
| camera right | 1.051 px | 1.190 px |
| LiDAR | 1.084 cm | 1.024 cm |
| radar 32 (not judged) | 49.4 cm | 51.9 cm |

**C passes** in both runs. Whether the recorded scene is also one of the 21 stored poses was not checked, so this is not an
independent accuracy test.

```
[demo] Optimization done: CONVERGENCE. Initial cost: 1060390.993995 => Final cost: 9893.341861
[demo] converged True, every RMSE lower or equal False, poses within limits False
[gnss-sim] INS translation error: mean 0.0139265, max 0.0291521 m
[gnss-sim] RESULT: FAIL
[live] board poses 21 -> 22
[live] RESULT: PASS
[demo] RESULT: FAIL
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/UniBwTAS__sensor_calib_tas.git
cd UniBwTAS__sensor_calib_tas
docker build --build-arg JOBS=3 -t osrr/unibwtas__sensor_calib_tas:demo .
docker run --rm osrr/unibwtas__sensor_calib_tas:demo          # parts A and B
# part C: put these two files of upstream branch iros2026 in <bag>:
#   demo/calibrate_mucar3/metadata.yaml and demo/calibrate_mucar3/calibrate_mucar3.db3 (Git LFS, 1.1 GB)
docker run --rm -v <bag>:/bag:ro osrr/unibwtas__sensor_calib_tas:demo
```

The exit code is 1, because parts A and B fail their criterion.

## Limitations / notes

- Part B is a simulation of our own, not the paper's experiment. The truth is chosen freely, the target poses are those of the real solve,
  antenna noise is Gaussian with the sigmas of `sensor_config_touareg_utm.yaml` (1, 1, 2 cm), and the INS position and orientation are noise-free.
  It tests the estimator, not RTK or INS errors.
- Part B calls the upstream classes `NavSatToInsFrame` and `SensorCalib` directly. The local UTM points are computed by our program, so
  `navsat_to_local_utm` was built but not run, and neither GNSS ROS node was run.
- Not built or run: `rqt_sensor_calib`, ROS 1, branches `itsc2025` and `master`.
- Loading a saved file into a session without measurements replaces the configured sensors and target by those of the file
  (`sensor_calib.cpp`, `importSaved`). Read from the code: GNSS sensors in the configuration would then be lost. Not tested in the node.

## Reviewer note (2026-12-22)

- Result `partial` confirmed. The software of the paper runs on the authors' recorded data and the solver converges, but no number of the paper could be compared, because the paper is not public, and the GNSS part, which is what the paper adds, was only tested with simulated antennas.
- Checked: the criterion file is older than the first build; the statistics of part B were recomputed from the 20 seeds of runs 6 and 7 (identical); `messages/radar_msgs/package.xml` of `tas_radar` has no `<build_type>` on `master` and has it on `rosx`, while the README of `iros2026` clones the repository without naming a branch (lines 85 and 118; only line 118, in the ROS 2 section, is affected).
- The failures of part A come from our own expectations (a screenshot taken for a reference result, and an RMSE that starts at 0 by construction), so they say nothing against the tool.
