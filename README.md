# Argus Panoptes — GNSS-Denied UAV State Estimation & Autonomy Research Sandbox

> Research sandbox for tightly-coupled LiDAR-Inertial-Visual Odometry (`sar_core`, `sar_spp_lio`), mid-flight GNSS-to-Vision PX4 EKF2 handoff, and autonomous UAV perception in ROS 2 Jazzy + Gazebo Harmonic.

Started as a multi-terrain Search-and-Rescue (SAR) simulation testbed (forest, depot, maritime, and farm environments with onboard person detection) and evolved into a systems-level research workspace comparing classical `FAST-LIVO2`-style estimation against point-by-point / learned-feature architectures under GNSS denial and geometric degeneracy.

---

## Workspace Packages & Status

| Package | Architecture / Role | Status |
| :--- | :--- | :--- |
| **`sar_core`** | Clean-room C++17 `FAST-LIVO2`-style tightly-coupled LIVO: 18-DOF manifold IESKF (`SO(3) x R^15`, Information-form `LDLT`), dynamic `ikd-Tree` with AABB `max_dist_sq` pruning & spatial deduplication, OpenMP 5-NN PCA surfels, Direct Photometric VIO (`VisualProcessor`), and covariance-aware PX4 External Vision output. | **Active / Tested in SITL** (Depot + outdoor GNSS-cut flights operational) |
| **`sar_spp_lio`** | Experimental successor exploring `Point-LIO`-style updates, fixed-capacity open-addressed `iVox` spatial hashing (`2^20` buckets, `2^15` voxel pool, `32` pts/voxel ring), and optional CUDA/TensorRT `SuperPoint + LightGlue` frontend (`ENABLE_TENSORRT_VIO`). | **WIP Research Prototype** (`iVox`, `IESKF`, `LidarProcessor` drafted; node loop & TensorRT VIO scaffolded) |
| **`sar_bringup`** | Simulation launch orchestration (`depot_sim.launch.py`, `forest_sim.launch.py`, `maritime_sim.launch.py`, `farm_sim.launch.py`), `ros_gz_bridge`, MAVLink GCS/EKF2 config (`gcs_heartbeat.py`), and GT/EKF2/LIVO trajectory plotting (`plot_trajectories.py`). | **Operational** |
| **`sar_perception`** | PX4 Offboard SITL keyboard controller with live GNSS-cut toggle (`movement_sitl.py`), legacy velocity controller (`movement.py`), and `YOLO26n` person detection prototype (`detection.py`). | **Operational** |
| **`sar_simulation`** | Gazebo Harmonic SDF worlds (`depot_world.sdf`, `forest_world.sdf`, `maritime_world.sdf`, `farm_world.sdf`, `pure_lidar_world.sdf`) and custom `x500` airframes (`x500_mono_cam_down`, 32-beam GPU LiDAR, rangefinder, gimbal variants). | **Operational** |

*(Note: `PX4-Autopilot` and `px4_msgs` are built inside the Docker image; `kiss-icp` was included earlier for baseline comparison.)*

---

## `sar_core` Estimator Architecture

```text
PX4 SensorCombined (250 Hz FRD->FLU, gyro_integral_dt PLL synced to /clock)
   │
   ▼
IMUProcessor ──► 4 ms Nominal Kinematics + 18x18 Covariance (Phi * P * Phi^T + Qd)
   │
   ├──► /x500/lidar/points (5 Hz, 32-beam) ─► LidarProcessor (VoxelGrid + ikd-Tree + OpenMP 5-NN Surfels)
   │                                              │
   └──► /camera_down/image_raw (30 Hz MONO8) ──► VisualProcessor (LiDAR-anchored hosts, Huber IRLS)
                                                  │
                                                  ▼
                         Chronological Event Loop ─► 18-DOF Manifold IESKF (Information-Form LDLT)
                                                  │
                              ┌───────────────────┴───────────────────┐
                              ▼                                       ▼
             /fmu/in/vehicle_visual_odometry              /sar/lio/odometry & /sar/lio/path
            (Startup-FRD, cov diagonals, DEGEN            (Startup-FLU Pose + 6x6 Covariances
             coasting via MicroXRCEAgent -> PX4)           for RViz & trajectory analysis)
```

### Key Engineering Problems Investigated & Fixed

1. **Cross-Domain Clock Drift & Slow-Motion Sim Immunity (`sar_livo_node.cpp`):**
   MicroXRCE-DDS timesync stamps PX4 `SensorCombined` in 1.0x wall-clock epoch while Gazebo `/clock` runs below real-time (~0.25–0.3x RTF in complex PBR worlds). Integrating PX4's `gyro_integral_dt` intervals anchored and gently phase-locked (`0.01 * err` clamp) to ROS `/clock` preserves clean 4 ms IMU spacing without clock-jump resets.
2. **`ikd-Tree` O(N) Stall Fix & Pad-Idle Deduplication (`ikd_Tree.cpp`):**
   Fixed missing `box_dist_sq <= max_dist_sq` pruning when `heap.size() < k_nearest` (which degraded `Add_Points` new-voxel `1-NN` checks and sparse `5-NN` lookups into full-tree scans), moved to squared-distance `thread_local` heaps, added `0.5 * voxel_size` spatial deduplication, and downsampled Scan 0 before `init_map`. On synthetic 19.6k-pt / 2k-query benchmarks (`-O3`), `5-NN` query batch time dropped from `253.6 ms` to `0.56 ms` and `Add_Points(downsample=true)` dropped from `442.5 ms` to `4.64 ms`.
3. **Mid-Flight GNSS-to-EV Handoff & Degeneracy Coasting (`movement_sitl.py`, `gcs_heartbeat.py`, `sar_livo_node.cpp`):**
   `movement_sitl` flips `EKF2_GPS_CTRL=7 / EV=0` ↔ `GPS=0 / EV=7` at runtime (`G` key) while keeping `EKF2_HGT_REF=0` (Baro). `sar_livo_node` publishes `POSE_FRAME_FRD` poses with live `state.cov` diagonal variances—including propagated IMU state + variance growth during `DEGEN`—so PX4 down-weights degraded axes instead of hitting EV timeout.
4. **Downward Direct Photometric VIO Sync & Empirical Limits (`sar_livo_node.cpp`, `visual_processor.cpp`):**
   Configured pinhole intrinsics (`fx = fy = 269.97` for `640x480` 1.74 rad HFOV `mono_cam`) and downward optical-to-FLU extrinsics (`R_IC`), merged `vio_queue_` and `lidar_queue_` chronologically to prevent camera frames from advancing `imu_processor_` past queued LiDAR scans, and anchored keyframe hosts *after* tracking. Empirical warehouse testing also confirmed that smooth low-gradient concrete floors starve intensity-gradient host selection (`min_grad`), directly motivating the `iVox` + TensorRT `SuperPoint`/`LightGlue` pipeline in `sar_spp_lio`.

---

## Stack & Quickstart

- **Base Environment ([`Dockerfile`](Dockerfile)):** Ubuntu 24.04 / ROS 2 Jazzy (`osrf/ros:jazzy-desktop-full`), Gazebo Harmonic (`ros-jazzy-ros-gz`), CUDA 12.6 + TensorRT (`libnvinfer-dev`), PyTorch + `ultralytics`, `PX4-Autopilot` SITL, `Micro-XRCE-DDS-Agent`, `px4_msgs`.

### 1. Build & Enter Container
```bash
docker compose up -d --build
docker exec -it sar_drone_container /bin/bash
```

### 2. Build Workspace Packages
```bash
source /opt/ros/jazzy/setup.bash
cd /home/inigo/ros2_ws
colcon build --packages-select sar_core sar_bringup sar_perception sar_simulation --symlink-install
source install/setup.bash
```

*(Experimental `sar_spp_lio` builds separately with `colcon build --packages-select sar_spp_lio`; TensorRT VIO toggle is `-DENABLE_TENSORRT_VIO=ON`.)*

### 3. Run Depot LIVO Simulation + Offboard GNSS-Cut Test
- **Terminal 1 (Gazebo + `ros_gz_bridge` + PX4 SITL + MicroXRCEAgent + RViz + `sar_livo_node`):**
  ```bash
  ros2 launch sar_bringup depot_sim.launch.py
  ```
- **Terminal 2 (Offboard teleop + mid-flight GNSS cut):**
  ```bash
  ros2 run sar_perception movement_sitl
  ```
  Controls: `W/S` forward/back, `A/D` left/right, `Z/X` climb/descend, `Q/E` yaw, `C` auto-land, **`G` toggle GNSS cut ↔ External Vision (`sar_core` LIVO)**.
- **Terminal 3 (Optional live trajectory plotter — `Ctrl+C` after flight to save `/home/inigo/ros2_ws/drift_analysis.png`):**
  ```bash
  python3 /home/inigo/ros2_ws/sar_bringup/scripts/plot_trajectories.py
  ```

---

## Current Research Roadmap

- [x] `sar_core` baseline stabilization (sim-time IMU PLL, `ikd-Tree` pruning/dedup, FRD EV covariance coasting, downward photometric VIO sync)
- [ ] Quantitative trajectory/consistency metrics suite (XY/Z/3D ATE, RPE, NEES vs `state.cov`, GNSS-off benchmark isolation) + autonomous Local-NED Offboard waypoint loop
- [ ] Complete `sar_spp_lio` (`Point-LIO` kinematics, `iVox` eviction/k-NN completion, CUDA/TensorRT `SuperPoint` + `LightGlue` frontend) and benchmark directly against `sar_core`
- [ ] Integrate downstream onboard perception (`YOLO26n`) & multi-UAV autonomy once GNSS-denied state estimation is finalized
