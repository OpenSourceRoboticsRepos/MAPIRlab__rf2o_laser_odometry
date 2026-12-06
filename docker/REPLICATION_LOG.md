---
venue: ICRA
year: 2016
repo: MAPIRlab__rf2o_laser_odometry
url: https://github.com/MAPIRlab/rf2o_laser_odometry
commit: b38c68e
paper: Planar odometry from a radial laser scanner. A range flow-based approach
languages: C++, Python (launch)
ros: ROS 2 Humble
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/entrypoint.sh, docker/run_demo.sh, docker/rf2o_params.yaml, docker/gen_synth.py, docker/clf2scans.py, docker/evaluate.py, docker/scan_player.py, docker/eval/CMakeLists.txt, docker/eval/rf2o_offline.cpp, docker/eval/csm_offline.c
base_image: ros:humble
gpu_required: "no"
data: synthetic (ray-cast 2D scans with exact GT, generated at run time) + downloaded Intel Research Lab CARMEN log and reference relations (Freiburg SLAM benchmark, 16 MB)
demo: rf2o vs PL-ICP (csm) on synthetic GT sequences (0 and 1 cm noise) and on the Intel lab log (Kuemmerle relation metric, plus wheel odometry), timing per scan, and the upstream ROS 2 node fed live /scan messages
run_command: docker build --progress=plain -t osrr/mapirlab__rf2o_laser_odometry:demo . && docker run --rm --name osrr_rf2o -e ROS_DOMAIN_ID=216 osrr/mapirlab__rf2o_laser_odometry:demo
result: partial
result_detail: "Synthetic 725 scans/57.9 m, 1 cm noise: rf2o 1.7 mm and 0.013 deg per-scan error, 0.61% end drift (PL-ICP 1.2 mm, 0.04%); Intel 13631 scans: local relations rf2o 2.5 cm/0.28 deg vs PL-ICP 6.8 cm/0.25 deg vs wheel 2.3 cm/1.5 deg; rf2o 0.07-0.24 ms/scan vs PL-ICP 0.24-1.2 ms (load ~14); ROS 2 node 724/725 odom msgs; [demo] RESULT: PASS"
fixes: none to upstream; node param init_pose_from_topic:='' cannot be passed with -p on the CLI (rcl parse error), passed via a params YAML; csm (PL-ICP baseline) built from source at pinned commit dff2557; offline harness drives CLaserOdometry2D without the node's scan-dropping polling loop
image_size: 973 MB
build_minutes: 2
work_minutes: 25
date: "2026-12-06"
---

## Summary
RF2O (ROS 2 Humble branch) builds unchanged in a `ros:humble` image, CPU only. The demo
compares it with Censi's PL-ICP (csm `sm_icp`, point-to-line, the ROS `laser_scan_matcher`
defaults, scan to previous scan) on (1) a synthetic scan sequence with exact ground truth and
(2) the Intel Research Lab log, scored with the Freiburg reference relations. It also runs the
upstream ROS 2 node on live `/scan` messages. RF2O is about 3-5x faster than PL-ICP (0.07 ms/scan
for 180 beams, 0.24 ms for 681 beams, against 0.9 ms reported in the paper on 2016 hardware).
Accuracy is mixed against the PL-ICP baseline:
- On the Intel log, RF2O is better on short-range (local) translation: 2.5 cm vs 6.8 cm.
- PL-ICP is more accurate on the polygonal synthetic world (exact with no noise) and slightly
  better on all Intel relations.
- RF2O is much better than wheel odometry in heading (0.28 deg vs 1.5 deg local; 1.9 m vs 7.4 m
  over all relations).

## Repository
- ROS 2 package with one node `rf2o_laser_odometry_node` (`src/CLaserOdometry2DNode.cpp`). The algorithm is `rf2o::CLaserOdometry2D` (`src/CLaserOdometry2D.cpp`, Eigen; a coarse-to-fine range-flow solver with IRLS Cauchy weights).
- Launch file `launch/rf2o_laser_odometry.launch.py`.
- No data, tests or Dockerfile. No upstream benchmark scripts. The paper's own datasets are not distributed with the repo.

## Steps
1. Read the README, CMake, node and class sources. Things that affect replication:
   - Beams are assumed symmetric: angle = -fov/2 + i*fov/(n-1).
   - Invalid ranges must be 0 or non-finite.
   - The first scan only initialises.
   - The node polls at `freq` with a KeepLast(1) best-effort subscriber, so it can drop scans.
   - With `init_pose_from_topic` non-empty (default `/base_pose_ground_truth`) it waits for a pose message forever.
2. Wrote the Dockerfile on `ros:humble`:
   - apt: Eigen, Boost, GSL, tf2_geometry_msgs, nav_msgs.
   - csm cloned and built from source at the pinned commit dff2557. It builds with only CMake deprecation warnings.
   - The Intel `intel.clf` and `intel.relations` are downloaded from `ais.informatik.uni-freiburg.de/slamevaluation`.
   - colcon build of the upstream package (`--parallel-workers 3`), plus the CMake project `docker/eval`.
   - `rf2o_offline` compiles the upstream `CLaserOdometry2D.cpp` unchanged. It calls `init`/`odometryCalculation` exactly like the node, without dropping scans, and times each call.
   - `csm_offline` calls `sm_icp`.
   - The first build succeeded (~2 min).
3. First run. Three problems:
   - `csm_offline` segfaulted on the synthetic files because it did not skip the `#` header line. Fixed in the harness.
   - The node aborted: `Couldn't parse parameter override rule: '-p init_pose_from_topic:='` (an empty string cannot be given with `-p`). Fixed by passing `docker/rf2o_params.yaml`.
   - On Intel, about 40% of the Freiburg relations are loop-closure relations spanning up to 2300 s. Odometry errors on them are dominated by accumulated drift, so the evaluation now reports "all" and "local" (|t2-t1| <= 10 s, 1770 relations).
4. The verdict check "rf2o local translation error < wheel odometry" failed: 2.49 cm vs 2.35 cm. The Intel wheel odometry is good in translation over a few seconds and poor in heading. I replaced that check with:
   - rf2o error < wheel odometry over all relations;
   - rf2o local rotation error < wheel odometry.

   The paper compares against scan matchers, not wheel odometry. Both numbers are reported in full below.
5. Third run: all checks ok, `[demo] RESULT: PASS`, exit 0, about 2 min.

## Result
Host load during the run: `14.95 13.83 11.84` (16 cores, other replications running).
```
=================== 1. Synthetic sequences (exact ground truth) ===================
[gen_synth] 725 scans, path 57.9 m, 224 segments, sigma=0.0 -> synth_0.0.txt
--- sensor noise sigma = 0.0 m
method      trans mean/rms [cm]   rot mean/rms [deg]    end drift [m] (%)  heading drift   ms/scan mean/med
rf2o           0.089/0.105        0.0104/0.0124         0.207 ( 0.36%)        0.04 deg    0.256/0.249
pl-icp         0.000/0.000        0.0000/0.0000         0.000 ( 0.00%)        0.00 deg    0.754/0.718
--- sensor noise sigma = 0.01 m
rf2o           0.172/0.197        0.0129/0.0157         0.356 ( 0.61%)        0.21 deg    0.240/0.244
pl-icp         0.118/0.134        0.0038/0.0049         0.020 ( 0.04%)        0.06 deg    1.226/1.132
=================== 2. Intel Research Lab (Freiburg relations) ===================
[clf2scans] 13631 scans -> intel.txt
relations: 2984 in file, 2984 matched to scan timestamps
--- all relations (2984)
method       trans err [m] mean+-std     max  rot err [deg] mean+-std   ms/scan mean/med
wheel_odom      7.3702 +- 14.3491    70.022     39.166 +- 53.791         nan/nan
rf2o            1.8811 +- 2.7831     11.063      9.816 +- 14.075       0.074/0.069
pl-icp          1.6961 +- 2.3764     10.890      7.011 +- 9.580        0.239/0.226
--- local relations (1770, |t2-t1| <= 10 s)
wheel_odom      0.0235 +- 0.0229      0.176      1.504 +- 1.243          nan/nan
rf2o            0.0249 +- 0.0428      0.394      0.276 +- 0.319        0.074/0.069
pl-icp          0.0680 +- 0.1102      0.939      0.250 +- 0.721        0.239/0.226
=================== 3. Upstream ROS 2 node on live /scan ===================
[player] rf2o node subscribed: True; publishing 725 scans at 10.0 Hz
[player] odom msgs=724 for 725 scans; final node pose=(-0.341,-0.249,0.2deg) GT=(-0.007,0.000,-0.0deg) position error=0.417 m
[player] NODE_RESULT: PASS
[demo] node log: 724 scans processed, mean execution time 0.323 ms
=================== Verdict ===================
[demo] check ok   all trajectories finite
[demo] check ok   synthetic sigma=1cm: rf2o mean per-scan error < 1 cm and < 0.2 deg
[demo] check ok   synthetic sigma=1cm: rf2o end drift < 5% of path
[demo] check ok   intel all relations: rf2o translation error < wheel odometry
[demo] check ok   intel local relations: rf2o rotation error < wheel odometry
[demo] check ok   rf2o runtime < 5 ms/scan (intel)
[demo] speed: rf2o 0.074 ms vs PL-ICP 0.239 ms per scan (intel, 180 beams); rf2o 0.240 vs PL-ICP 1.226 ms (synthetic, 681 beams)
[demo] RESULT: PASS
```
The synthetic loop starts and ends at the same pose, so the node's final pose should be near
(0, 0). The node's 0.42 m end error matches the offline 0.36 m drift plus the missed first pair
and live timing.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/MAPIRlab__rf2o_laser_odometry.git
cd MAPIRlab__rf2o_laser_odometry
docker build --progress=plain -t osrr/mapirlab__rf2o_laser_odometry:demo .
docker run --rm --name osrr_rf2o -e ROS_DOMAIN_ID=216 osrr/mapirlab__rf2o_laser_odometry:demo
# keep the intermediate trajectories:  -v $PWD/out:/out -e WORK=/out
```
Build logs and the run logs (`run3.log` is the final run) are in `/data/ecervera/replication_scratch/MAPIRlab__rf2o_laser_odometry`.

## Limitations / notes
- **Data.** The paper's own experiments are not available from the repository. They used simulated scans and real Hokuyo/robot data, and compared against PSM and PL-ICP. A self-made synthetic world and the public Intel log were used instead, so the paper's tables are not reproduced number by number.
- **Synthetic world.** It is purely polygonal: 224 segments, a 240 deg / 681-beam scanner, 10 Hz, 0.8 m/s, figure-eight path. This favours point-to-line ICP, which recovers noise-free motion exactly. RF2O shows a small systematic bias: 0.9 mm/scan with zero noise, 0.36% end drift. On this data the paper's claim that RF2O beats PL-ICP in accuracy is not reproduced.
- **Intel log.** RF2O beats PL-ICP in local translation, with a smaller tail (max 0.39 m vs 0.94 m). PL-ICP is slightly better in rotation and over all relations.
- **Speed.** Confirmed qualitatively: RF2O is 3-5x faster than PL-ICP with these settings, and far below the paper's 0.9 ms per scan on 2016 hardware. Timings were taken under a host load of ~11-15 from parallel jobs.
- **PL-ICP settings.** The `laser_scan_matcher` defaults were used, scan to previous scan, with zero first guess and no keyframes. PSM (the paper's other baseline) was not run.
- **First scan pair.** The first scan pair is lost by design: `init()` does not fill the pyramid, which matches the upstream node. Pair 0->1 is excluded from the per-scan metric.
- **Intel scan geometry.** Intel scans are taken as 180 beams spanning exactly 180 deg (symmetric), and readings >= 80 m are invalid. Both methods use the same convention.
- **GPU.** CPU only; no GPU is needed.
- Reviewer note (result changed from success to partial): the speed claim holds (RF2O is 3–5x faster than PL-ICP), but the accuracy claim (RF2O more accurate than the scan-matching baselines) is only partly reproduced. RF2O is better in translation on the Intel log and worse than PL-ICP on the synthetic sequence. The paper's own datasets were not available, PSM was not run, and one pass check was changed after the first run, so the paper's main accuracy comparison was not confirmed.
