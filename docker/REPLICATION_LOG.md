---
venue: IROS
year: 2025
repo: kafeiyin00__LiMo-Calib
url: https://github.com/kafeiyin00/LiMo-Calib
commit: 7fd2ce0
paper: "LiMo-Calib: On-Site Fast LiDAR-Motor Calibration for Quadruped Robot-Based Panoramic 3D Sensing System"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/fetch_data.sh, docker/demo/run_demo.bash, docker/demo/extract.launch, docker/demo/calib_demo.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: downloaded authors' sample bag a.bag (Google Drive, 445.5 MB)
demo: headless visualization.launch extraction (bag -> deskewed TXT) then convertTXT2NP + rotorlidar.py steps (pyCalib.Calib and Calib_reweight on 500k points) with a per-voxel plane-fit check
run_command: docker/fetch_data.sh <data> && docker build -t osrr/kafeiyin00__limo-calib:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_OUT=/out -v <data>:/data:ro -v <out>:/out osrr/kafeiyin00__limo-calib:demo
result: partial
result_detail: "Sample bag: 1198 scans extracted, 1.30M pts; on 500k pts Calib -> pitch -60.157 roll 0.225 deg x -4.65 cm (Ceres 4 iters, 11-34 s on 3 CPUs), Calib_reweight -> pitch -60.430 roll 0.331 deg x -3.56 cm (0.1 s); voxel plane MSE 2.12e-3 -> 1.18e-3 / 1.11e-3 m^2 (x1.8/x1.9); PASS. Paper's Table I sites, plane-MSE and Fast-LIO APE numbers not reproducible (data not released)"
fixes: no source changes; Sophus 1.22.10 built from source (not packaged for focal); Ceres 1.14 + fmt + pybind11 from apt; message targets built before the rest (no add_dependencies); headless launch without RViz with bag/output args; output paths parameterized instead of the hard-coded /home/leo paths
image_size: 4.3 GB
build_minutes: 1
work_minutes: 30
date: "2026-12-18"
---

## Summary

LiMo-Calib calibrates the extrinsic between a Livox LiDAR and the motor that rotates it
(roll, pitch, x, y; yaw/height fixed by mechanics) from raw geometry. The ROS Noetic package
builds unmodified in a `ros:noetic-perception-focal` image (Ceres 1.14, Sophus 1.22.10, pybind11).
The headless demo runs the README's three steps on the authors' 445 MB sample bag: extraction node
(bag -> 1.30 M deskewed points with motor angle), TXT -> NPZ, and `pyCalib.Calib` +
`pyCalib.Calib_reweight` with the arguments of `scripts/rotorlidar.py`. Both calibrations move the
mounting from the nominal (0, -60 deg, 0) to about pitch -60.2/-60.4 deg, roll 0.2/0.3 deg,
x -4.7/-3.6 cm and roughly halve the per-voxel plane-fit MSE of the panoramic cloud. Marked
`partial` because the paper's evaluation (three sites, plane MSE in Table I, APE with Fast-LIO)
uses data not released, so the paper's numbers cannot be checked; only the sample bag ran.

## Repository

- `src/rot_radar_lidar_node.cpp` (`motor_lidar_calib_node`, `launch/visualization.launch`):
  offline bag reader; interpolates the motor angle from `/rotorpos` (std_msgs/String
  "Position:<deg>") per Livox point, publishes the cloud and writes a 9-column TXT.
- `src/pyCalib.cpp`: pybind11 module, Ceres problem (point pairs on a local plane seen at motor
  angles > 60 deg apart, point-to-plane residual along the normal, Huber 0.3, roll/pitch-only
  SO3 update + free translation).
- `scripts/convertTXT2NP.py`, `scripts/rotorlidar.py`: hard-coded paths of the authors' machine.
- `src/calibration_node.cpp`: older extraction node. No tests, no Dockerfile.

## Steps

1. Read README/CMake/sources. Dependencies: Noetic, Ceres (uses `LocalParameterization`, so
   < 2.2; apt 1.14 fine), Sophus (templated API, needs fmt; links `fmt`), pybind11
   (`find_package(pybind11 PATHS /usr/local/lib/python3.8/dist-packages)`, apt `pybind11-dev` is
   found through the default paths).
2. Downloaded the sample bag via the public Drive link with `curl` (`drive.usercontent.google.com
   ... confirm=t`), 467,183,998 bytes, `#ROSBAG V2.0`. Topics: `/livox/lidar` 1199,
   `/rotorpos` 11192, `/livox/imu`, `/rotor_velocity`; 119 s.
3. Dockerfile: `ros:noetic-perception-focal`, apt `libceres-dev libfmt-dev pybind11-dev
   python3-{numpy,matplotlib,seaborn} ros-noetic-{tf,eigen}-conversions`, Sophus 1.22.10 from
   git (header-only install). The package is copied to `/catkin_ws/src/LiMo-Calib` because
   CMakeLists includes `./../../devel/include`. Since the executables lack
   `add_dependencies` on the message target, `catkin_make -j3 motor_lidar_calib_generate_messages_cpp`
   runs first, then `catkin_make -j3`. Build passed first time (only deprecation/format
   warnings), ~1 min (base image cached). All builds/runs limited to 3 jobs / `--cpus=3`
   (`make -j3`, `docker run --cpus=3`).
4. Demo scripts in `docker/demo/`: `extract.launch` (visualization.launch without RViz,
   `required="true"`, bag/output as args), `calib_demo.py` (convertTXT2NP + rotorlidar.py's
   calls, imports rotorlidar.py with `runpy` to reuse its `pyCalib` import and
   `visualize_normal_distribution`, outputs to `DEMO_OUT`), `run_demo.bash` (orchestration).
   Added a check: numpy copy of `ProjectionUsingCalibParam`, 0.5 m voxels with >= 30 points,
   mean smallest covariance eigenvalue (mean squared point-to-plane distance); PASS if both
   calibrations lower it vs. the initial guess. Runs as non-root user `limo`.
5. First run PASS (25 s total). Added `python3 -u` so Python and C++ output interleave; re-ran
   (same numbers, deterministic). Extra run with all 1.30 M points (`DEMO_ROWS=2000000`): PASS,
   Calib pitch -60.270 roll 0.334 deg x -4.07 cm (99 s), Calib_reweight pitch -60.371 roll
   0.493 deg x -2.15 cm; plane MSE 2.41e-3 -> 1.36e-3 / 1.48e-3 m^2.

## Result

```
[demo] extraction took 4 s; 1198 scans handled
[demo] loaded (1301932, 9) from TXT in 5.3 s, saved a.npz
[demo] using 500000 points, motor angle span 359.8 deg over 2.9 s
allCorres size: 1530353            (Calib, voxel 1.0 m)
   4  6.709288e+04    1.00e-01    1.14e+01 ...      (Ceres LM, 4 iterations)
allCorres size: 4398               (Calib_reweight, voxel 2.0 m)
[demo] ---- summary ----
[demo] initial         yaw=   0.000 pitch= -60.000 roll=   0.000 deg  x=+0.0000 y=+0.0000 z=+0.0000 m  dt=+0.00000  plane-MSE=2.124e-03 m^2 (2646 voxels)
[demo] Calib           yaw=  -0.001 pitch= -60.157 roll=   0.225 deg  x=-0.0465 y=+0.0013 z=+0.0700 m  dt=+0.00000  plane-MSE=1.178e-03 m^2 (2636 voxels)  time=34.47 s
[demo] Calib_reweight  yaw=  -0.003 pitch= -60.430 roll=   0.331 deg  x=-0.0356 y=-0.0027 z=-0.0001 m  dt=+0.00000  plane-MSE=1.114e-03 m^2 (2599 voxels)  time=0.09 s
[demo] plane-MSE reduction: Calib x1.80, Calib_reweight x1.91
[demo] RESULT: PASS
```

Outputs in `DEMO_OUT`: `a.txt`, `a.npz`, `a.pcd` (initial), `a_fine.pcd`, `a_fine_reweighted.pcd`,
`extract.log`. `Calib` took 11.4 s in the first run and 34.5 s in the second (same input,
Ceres `num_threads=20` under a 3-CPU quota); README claims < 10 s for 0.5 M points on an
i7-10875H.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/kafeiyin00__LiMo-Calib.git
cd kafeiyin00__LiMo-Calib
docker/fetch_data.sh <data>                       # 445 MB -> <data>/a.bag
docker build -t osrr/kafeiyin00__limo-calib:demo .
mkdir -p <out> && chmod 777 <out>                 # container runs as uid 1000
docker run --rm -e DEMO_OUT=/out -v <data>:/data:ro -v <out>:/out osrr/kafeiyin00__limo-calib:demo
# all extracted points instead of the first 500k:
docker run --rm -e DEMO_ROWS=2000000 -e DEMO_OUT=/out -v <data>:/data:ro -v <out>:/out osrr/kafeiyin00__limo-calib:demo
```

## Limitations / notes

- Paper numbers (Table I: plane MSE 5.09e-3 -> 4.39e-4 m on Site 2; APE with Fast-LIO 4.84 ->
  0.09 m) need the three site datasets and ground truth, which are not released; the demo's
  plane-MSE metric is my own (voxel smallest eigenvalue), not the paper's, so it is not comparable.
  No ground-truth extrinsic is available for the sample bag.
- Observations on the code (not changed):
  - `saveLiDARRotorFile` writes only the scans still queued after `SpinOffline`; on the sample bag
    that is the last ~7.6 s (1.30 M points) of the 119 s bag. It also `return`s without `fclose`
    when a scan has < 20 motor readings.
  - Translation is a free 3-vector (the `LocalParameterizationXY` is unused), so z (along the motor
    axis, unobservable) drifts in `Calib` (+7 cm) while the README describes 4-DOF (roll, pitch, x, y).
  - The `dt` parameter does not enter the residual (`refTimeMat`/`srcTimeMat` unused) and stays 0.
  - In `Calib_reweight` the normal binning ("normal-aware sampling") only fills the optional
    `normal_vectors_{before,after}.txt` dumps and does not select correspondences; the dumps are
    only flushed when voxel `j % 1000 == 0` passes the planarity test, and were not written on
    the sample bag (so `normals_*.png` are not produced). The "quality-aware re-weighting" sets all
    correspondence weights to 1.0; `optimizeTime` is 1 in rotorlidar.py.
- CPU only; no GPU or NN code.

## Reviewer note (2026-12-18)

Checked in src/pyCalib.cpp:
- Every correspondence weight is set to 1.0 (lines 40, 488 and 755), so the "re-weighting" does not change the cost.
- `dt` is used to build `refTimeMat` and `srcTimeMat` (lines 199-200), but neither enters the residual at line 210, so `dt` has no effect and stays 0.
- rot_radar_lidar_node.cpp:419-421 returns early when fewer than 20 motor readings are valid.

Also checked in src/rot_radar_lidar_node.cpp, with a rerun of the extraction step on the sample bag:
- `saveLiDARRotorFile` (lines 385-475) is the only place that writes the TXT, and it loops over `livox_lidar_messages_`, the scans still queued after `SpinOffline`. In `SpinOffline` (lines 317-336) each new scan is pushed and at most one is popped and handled, so a backlog formed at the start never drains.
- On the sample bag, 1120 of the 1199 scans are handled (published) in `SpinOffline` and 79 stay queued. The TXT holds 77 scans (1,301,932 rows; time column spanning 7.6 s, the end of the 119 s bag).
- The 78th queued scan has 14 motor readings, so the `return` at line 421 ends the function; the last queued scan is skipped and the `fclose` at line 474 is not reached (the data is still flushed when the process exits).
- Both `ex_a_l_trans` blocks are added without a parameterization (pyCalib.cpp lines 506 and 830; `LocalParameterizationXY` at line 79 is not used), so z is free; Calib moved it by +7 cm.
- In `Calib_reweight`, `binned_normals`/`final_normals`/`final_weights` (lines 653-821) are only written to `normal_vectors_{before,after}.txt` (lines 872-895); `allCorres` (line 757) does not depend on them.

The result stays partial: the README pipeline runs on the authors' sample bag and both calibrations roughly halve the plane-fit error, but that is our own metric. The paper's Table I sites, ground truth and Fast-LIO APE could not be reproduced, because the data is not released.
