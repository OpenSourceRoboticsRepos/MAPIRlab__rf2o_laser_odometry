# CLAUDE.md

## What this is
`rf2o_laser_odometry` (MAPIR lab, Univ. of Malaga): RF2O, planar laser odometry from consecutive 2D
range scans (Jaimez, Monroy, Gonzalez-Jimenez, "Planar odometry from a radial laser scanner. A range
flow-based approach", ICRA 2016). Instead of matching correspondences it writes the range-flow
constraint for every beam in terms of the sensor velocity (vx, vy, w) and minimises a robust
(Cauchy, IRLS) cost in a coarse-to-fine pyramid with warping. This branch is the ROS 2 port (ament_cmake).

## Layout
- `src/CLaserOdometry2D.cpp`, `include/rf2o_laser_odometry/CLaserOdometry2D.hpp`: the algorithm
  (`init()` on the first scan, `odometryCalculation()` per scan: `createImagePyramid` ->
  per level `performWarping`, `calculateCoord`, `findNullPoints`, `calculaterangeDerivativesSurface`,
  `computeWeights`, `solveSystemNonLinear`, `filterLevelSolution` -> `PoseUpdate`). The class derives
  from `rclcpp::Node` only for logging/clock.
- `src/CLaserOdometry2DNode.cpp`: node `rf2o_laser_odometry_node`. Subscribes `laser_scan_topic`
  (best-effort, KeepLast 1), looks up TF `base_frame_id <- scan.frame_id` on the first scan, runs a
  polling loop at `freq` Hz, publishes `nav_msgs/Odometry` on `odom_topic` and TF odom->base_link.
  `init_pose_from_topic` (default `/base_pose_ground_truth`) must publish once before anything happens;
  set it to `''` to start at the origin.
- `launch/rf2o_laser_odometry.launch.py`: node with `/scan`, `/odom_rf2o`, freq 20.

Conventions/quirks: beams are assumed symmetric, angle = -fov/2 + i*fov/(n-1) with
fov = angle_max - angle_min; ranges <= 0 or non-finite are invalid (out-of-range readings must be
mapped to 0/inf); the first scan only initialises (the motion between scans 0 and 1 is lost);
`fps` is fixed to 1 internally (increments, not velocities).

## Build
ROS 2 Humble: `colcon build --packages-select rf2o_laser_odometry` (deps: rclcpp, tf2_ros,
tf2_geometry_msgs, nav_msgs, sensor_msgs, Eigen3, Boost).

## Docker (replication)
- `Dockerfile` (ros:humble): builds the upstream package unchanged, Censi's csm (PL-ICP baseline,
  commit dff2557) and the offline harnesses in `docker/eval/`; downloads the Intel Research Lab
  log + reference relations (Freiburg SLAM benchmark, 16 MB).
- `docker build -t osrr/mapirlab__rf2o_laser_odometry:demo .`
- `docker run --rm -e ROS_DOMAIN_ID=216 osrr/mapirlab__rf2o_laser_odometry:demo` runs
  `docker/run_demo.sh` (~2 min CPU): synthetic sequences with exact GT (`gen_synth.py`), Intel log
  (`clf2scans.py`, `evaluate.py relations`), and the real ROS 2 node fed by `scan_player.py`
  with `docker/rf2o_params.yaml`; ends with `[demo] RESULT: PASS|FAIL`.
- `docker/eval/rf2o_offline.cpp` drives `CLaserOdometry2D` exactly as the node does (but without
  dropping scans) and times `odometryCalculation`; `docker/eval/csm_offline.c` runs `sm_icp`
  (point-to-line, laser_scan_matcher defaults) scan-to-previous-scan. Scan file format, one line per
  scan: `t ref_x ref_y ref_th n fov rmax r_0..r_{n-1}`; outputs `t x y th ms`.
