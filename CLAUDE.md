# CLAUDE.md

## What this is

RFSift (Tang, Zhang et al., "Conquering Textureless with RF-referenced Monocular Vision for MAV State
Estimation", ICRA 2021): a monocular visual-inertial estimator for MAVs built on VINS-Fusion, extended with
one UWB anchor/tag pair that measures range and angle of arrival (Nooploop LinkTrack AoA). Two additions:

- **RF-visual-inertial fusion**: a `WirelessFactor` per sliding-window frame
  (`p_imu = p_anchor + R_anchor * range * (cos aoa, sin aoa, 0)`), the anchor pose being estimated once at
  initialization (`InitialWirelessFactor`, `Estimator::visualInitialAlign`), plus an optional EKF update.
- **RF-sifting**: in `Estimator::optimization()` the newest features are ranked by their reprojection error
  under the UWB-constrained pose and only the best `test_feature_num` enter the bundle adjustment
  (when the UWB RSSI is above `rssi_threshold`).

Hardware in the paper: MYNT EYE S1040 (left camera + IMU), Nooploop LinkTrack AoA nodes, DJI M100. No
dataset is released.

## Layout

- `vins_estimator/` - ROS package `vins` (VINS-Fusion + UWB). Nodes `vins_node`, `vins_s_node`, `vins_d_node`.
  `src/rosNodeTest.cpp` subscribes images, IMU and `/nlink_linktrack_aoa_nodeframe0`.
  `src/factor/wireless_factor.*`, `initial_wireless_factor.*`: UWB factors. `src/estimator/estimator.cpp`:
  `inputUWB`, `getUWBMeasurement`, `updateEKF`, RF-sifting in `optimization()`.
- `vins_estimator/src/estimator/mynt_eye_ros_wrapper/get_calib_info.cpp` - the parameter reader that reads
  the RFSift switches (`uwb`, `ekf`, `uwb_optimize`, `test_feature`, ...). It is only compiled into
  `vins_s_node` when the MYNT-EYE-S-SDK CMake package is found; the generic reader
  (`parameters.cpp`) ignores those keys. It gets the camera intrinsics from the MYNT driver service
  `/mynteye/get_info` (falls back to the authors' MYNT EYE intrinsics) and writes
  `device_params_left.yaml` next to the config file.
- `nlink_parser/` - Nooploop UWB ROS driver (upstream nooploop-dev/nlink_parser 03be9a2 + `rosTime` field);
  its git submodule `src/utils/nlink/nlink_unpack` is missing from this repository.
- `camera_models/`, `loop_fusion/`, `global_fusion/` - unchanged VINS-Fusion packages.
- `config/mynteye-s/mynt_mono_config.yaml` - the paper's configuration, with the switch table.

## Build (native)

Ubuntu 18.04 + ROS Melodic, Ceres, `ros-melodic-serial`; MYNT-EYE-S-SDK for `vins_s_node` with the
RFSift parameters; `nlink_unpack` checked out at `nlink_parser/src/utils/nlink/nlink_unpack`;
`catkin_make`. Run: `roslaunch vins mynteye-s-mono-imu.launch` (needs the camera and UWB hardware).

## Docker (replication)

- `Dockerfile` (root): `ros:melodic-perception-bionic`, apt Ceres 1.13, `ros-melodic-serial`; fetches
  `nlink_unpack` 6e6aed3; builds the workspace with `catkin_make -j3`, adding
  `docker/mynteye_stub` (empty CMake package `mynteye` so `vins_s_node` uses the RFSift parameter reader;
  no SDK symbol is used) and `docker/mynt_eye_ros_wrapper` (the `GetInfo` service type plus
  `calib_info_server.py`, which serves a camodocs pinhole yaml as the device calibration). Runs the
  `nlink_parser` gtest at build time.
- `docker/demo/run_demo.sh` (entrypoint): EuRoC V1_01_easy cam0 + imu0 bag, UWB range/AoA bag simulated
  from ground truth (`make_uwb_bag.py`), optional low-contrast copy (`make_lowtex_bag.py`); runs
  `vins_s_node` for modes `vins` (uwb 0), `vinsuwb` (uwb+ekf+uwb_optimize), `rfsift` (+ test_feature),
  evaluates ATE (`eval_ate.py`, SE3 alignment), prints `[demo] RESULT: PASS|FAIL`.
- Data: `docker/demo/fetch_euroc.sh <data> V1_01_easy` (ETH Research Collection, range-extracted).

```
docker build --progress=plain -t osrr/weisgroup__rfsift:demo .
docker run --rm --cpus=3 --name osrr_rfsift -e NVIDIA_VISIBLE_DEVICES=void \
  -e ROS_MASTER_URI=http://localhost:11369 -v <data>:/data:ro -v <out>:/out -e OUT=/out \
  osrr/weisgroup__rfsift:demo
```
