# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Code for "Universal Online Temporal Calibration for Optimization-Based Visual-Inertial Navigation Systems"
(Fan et al., ByteDance/PICO, ICRA 2025, arXiv 2501.01788). It is a fork of VINS-Mono (ROS 1, monocular VIO).
The camera-IMU time offset `td` (`t_IMU = t_cam + td`) stays a state of the sliding-window optimization, as in
VINS-Mono's own online calibration (Qin & Shen, IROS 2018). The difference is the visual residual model:

- VINS-Mono (`estimate_td: 1`, `factor/projection_td_factor.cpp`): shifts each observed feature along its
  image-plane velocity (from feature_tracker) by `td`.
- Proposed (`estimate_td2: 1`, `factor/projection_td2_factor.cpp`): shifts the IMU (body) pose of each
  keyframe to the image time with `td`, the estimated body velocity and the bias-corrected IMU angular velocity
  (`P + v*dtd`, `Q * exp(w*dtd)`). It needs no feature velocities.

Set exactly one of `estimate_td` / `estimate_td2` in `config/euroc/euroc_config.yaml` (upstream default:
`estimate_td2: 1`). `td_perturbation` (s) is added to the image stamp when aligning with the IMU buffer
(manual offset injection). The estimator prints `td <s>` per optimized frame and also writes
`<output_path>/td_no_loop.csv` (`stamp td_ms`) next to `vins_result_no_loop.csv`.

## Packages (catkin workspace)

- `camera_model/`, `feature_tracker/`, `pose_graph/`, `ar_demo/`, `benchmark_publisher/`: as VINS-Mono.
- `vins_estimator/`: changes are in `estimator.cpp` (td2 factor in the problem and in marginalization),
  `factor/integration_base.h` (stores `un_gyr` and the first-sample `front_un_gyr`), `estimator_node.cpp`
  (`td_perturbation`), `parameters.cpp`, `utility/visualization.cpp` (td log/file).

## Build / run (native)

Ubuntu 16.04/18.04, ROS Kinetic/Melodic, Ceres 1.12-1.14. `catkin_make`; `roslaunch vins_estimator euroc.launch`;
`rosbag play MH_01_easy.bag`.

## Docker (replication)

- `docker/Dockerfile` (upstream, unmodified, a copy of VINS-Mono's): `ros:kinetic-perception` + Ceres 1.12.0,
  builds as-is. Its `make -j$(USE_PROC)` expands to an unlimited `make -j`, so on a shared host build with
  the legacy builder and `--cpuset-cpus 0-2`. Tag `osrr/bytedance__ts_online_optimization:upstream`.
- `docker/Dockerfile.demo` adds `docker/demo/` -> `osrr/bytedance__ts_online_optimization:demo`.
- `docker/demo/run_demo.sh` (entrypoint) follows the paper's EuRoC protocol (Tables I/II). For each sequence
  (default V1_01_easy MH_05_difficult) and offset (`OFFSETS`, default 0 30 60 90 ms), `imu_shift_bag.py`
  writes an IMU-only bag on `/imu0_shift` with stamps shifted by +offset (expected td = +offset). It is played
  with the camera topic of the original bag. feature_tracker + vins_estimator run headless (loop closure off)
  in modes `ours` (td2), `vm` (VINS-Mono td) and `off` (no calibration; only at `OFF_OFFSETS`).
  `INJECT=perturb` uses `td_perturbation` instead of shifted bags. `PAR` runs in parallel, each with its own
  roscore port. `eval_td.py` gives the SE3-aligned ATE RMSE and the td trace (final, mean/std over the second
  half, value 5 s after the first estimate, convergence time to within 1 ms of the final value).
- Data: `docker/demo/fetch_euroc.sh <data> <SEQ...>` (ETH Research Collection HTTP range download),
  `asl_to_bag.py` (ASL -> rosbag with `/cam0/image_raw`, `/imu0`).
- Run: `docker run --rm --cpus=3 --name osrr_tsonline -e ROS_DOMAIN_ID=274 -e ROS_MASTER_URI=http://localhost:11574
  -v <data>:/data:ro -v <out>:/out -e OUT=/out osrr/bytedance__ts_online_optimization:demo`
  -> table and `[demo] RESULT: PASS|FAIL`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/bytedance__ts_online_optimization:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/bytedance__ts_online_optimization:demo osrr/bytedance__ts_online_optimization:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
