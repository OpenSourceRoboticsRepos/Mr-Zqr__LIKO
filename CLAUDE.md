# CLAUDE.md

## What this is

LIKO (ICRA 2024, Zhao et al.): a tightly coupled LiDAR-Inertial-Kinematic odometry for biped robots, built on
FAST-LIO2. An iterated EKF (IKFoM toolkit) propagates with the IMU (1 kHz), updates with LiDAR point-to-plane
residuals (ikd-Tree map, 10 Hz Velodyne VLP-16) and with leg-kinematic measurements (foot position/velocity in the
IMU frame, contact from the foot F/T sensors). Data: BHR-B3 biped rosbags with VICON ground truth
(forward_backward, square_walk, square_walk_long, walk_in_place, up_slope; Google Drive folder in the README).

## Build (ROS 1 catkin)

Needs ROS >= Melodic (tested here: Noetic), PCL >= 1.8, Eigen >= 3.3.4, `livox_ros_driver` in the same workspace
(only for its `CustomMsg`; it fetches/needs Livox-SDK), Python dev headers (`find_package(PythonLibs)`).
The `include/ikd-Tree` git submodule must be checked out (`git submodule update --init`).

```
cd <ws>/src && git clone --recursive <this repo> LIKO && git clone https://github.com/Livox-SDK/livox_ros_driver.git
cd <ws> && catkin_make && source devel/setup.bash
```

## Run

`roslaunch liko mapping_velodyne.launch [rviz:=false]` then `rosbag play <bag>`. Topics in (config/velodyne.yaml):
`/velodyne_points`, `/bhr_b3/imu`, `/bhr_b3/foot_state` (JointState: [l pos xyz, l vel xyz, r pos xyz, r vel xyz]
in the IMU frame), `/bhr_b3/{l,r}_foot_force`. Ground truth in the bags: `/vicon/bhr_b3` (marker = IMU + [0.047,
0.018, 0.484], identity rotation, from the Drive readme).
Outputs: `/Odometry` (10 Hz, IMU pose after each LiDAR update, stamped with the scan end time), `/path`,
`/cloud_registered`, `/liko` (1 kHz state after kinematic updates, stamped with `ros::Time::now()` and with a bug:
`orientation.w = geoQuat.x`, so only its position/velocity are usable).

## Architecture

- `src/laserMapping.cpp` -- node `liko_se`: callbacks, IEKF measurement models (LiDAR `h_share_model`, kinematic
  update `UpdateKinematicState`/`KinematicVelocityEstimation`), ikd-Tree map management, publishers, PCD saving.
- `src/IMU_Processing.hpp` -- IMU init, forward propagation, point de-skew.
- `src/preprocess.{h,cpp}` -- per-LiDAR-type point cloud preprocessing (Livox/Velodyne/Ouster).
- `include/use-ikfom.hpp`, `include/IKFoM_toolkit/` -- manifold state definition and iterated EKF.
- `include/ikd-Tree/` -- submodule (incremental kd-tree).
- `config/*.yaml`, `launch/mapping_*.launch` -- per-LiDAR parameters; only velodyne matches the dataset.
- The node writes `Log/` and `PCD/` under the source dir (compile-time `ROOT_DIR`); both directories must exist.

## Docker (replication)

- `Dockerfile`: `osrf/ros:noetic-desktop-full-focal` + Livox-SDK + livox_ros_driver + this repo, `catkin_make`,
  plus `evo==1.26.1` for evaluation. Build: `docker build -t osrr/mr-zqr__liko:demo .`
- `docker/fetch_data.sh <data> [square_walk|...|all]` -- download the bags from Google Drive.
- `docker/run_demo.sh [names]` (default CMD, `square_walk`): roscore, `liko_se` via `docker/liko_headless.launch`
  (= mapping_velodyne.launch without RViz and without PCD map saving), `rosbag play` at 1x, `rosbag record /Odometry`,
  then `docker/bag_to_tum.py` + `evo_ape`/`evo_rpe` (SE(3)-aligned) against `/vicon/bhr_b3`; prints
  per-bag APE/RPE and `[demo] RESULT: PASS|FAIL` (PASS: APE RMSE < `APE_MAX`, default 0.10 m, and /Odometry poses >= 90% of the scans).
  `docker run --rm --cpus=3 -v <data>:/dataset -v <out>:/output osrr/mr-zqr__liko:demo`
- Env: `ROS_PORT` (roscore port), `LAUNCH` (alternative launch file + args, e.g. the upstream
  `mapping_velodyne.launch rviz:=false`), `OUT`.
- Real-time playback: results depend slightly on CPU load (the node drops nothing but processes as data arrive).
- Known upstream bug: with `feature_extract_enable=1` (set in mapping_velodyne.launch; FAST_LIO uses 0 for Velodyne)
  `Preprocess::give_feature` (src/preprocess.cpp:505) writes past the end of `types` (AddressSanitizer:
  heap-buffer-overflow, vector resized at preprocess.cpp:382). liko_se then aborts nondeterministically with glibc
  heap-corruption messages (`malloc(): mismatching next->prev_size`, `free(): invalid next size`), at startup or
  mid-run, in about 1 of 3 runs. run_demo.sh detects the death (roslaunch exits), aborts the playback and restarts
  the bag (`RETRIES`, default 3).
- Build race: CMakeLists.txt has no `add_dependencies` on generated messages, so `catkin_make -jN` can fail with
  `liko/Pose6D.h: No such file`; the Dockerfile builds the message targets first.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/mr-zqr__liko:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/mr-zqr__liko:demo osrr/mr-zqr__liko:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
