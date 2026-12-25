# LiDAR-based Cone Detection Node for Formula Student Autonomous

A high-performance, real-time LiDAR processing node that detects traffic cones for Formula Student Autonomous racing cars, on ROS 2 Humble. The colour is assigned later by `lidar_camera_fusion`.

---

## 1. Project Overview

The node receives a raw point cloud from a mechanical rotating LiDAR (e.g. Hesai Pandar 40P) and processes it through a multi-stage sequential pipeline:
1.  **Clock Alignment**: Converts the LiDAR stamps to the clock of the camera and its IMU, and removes the identical points of the dual-return mode.
2.  **Spatial Truncation**: Discards out-of-range points (e.g., >25m) and the sensor blind spot (<0.25m).
3.  **High-Precision Deskewing**: Leverages IMU angular velocities and estimated linear velocity to correct point locations for vehicle motion during the rotation sweep.
4.  **Ground Segmentation**: Isolates the track surface from candidate obstacle points.
5.  **Voxel Filter** (optional, off by default): Downsamples the obstacle points.
6.  **Spatial Clustering**: Groups obstacle points into distinct volumetric objects.
7.  **Geometric Cone Estimation**: Computes PCA-derived features (linearity, verticality, planarity) to validate the geometric dimensions against regulation Formula Student cones.
8.  **Asynchronous Active Visualization**: Offloads rendering of markers and debug visualizers to a background worker thread.

---

## 2. Build Dependencies

Before compiling the node, ensure your ROS 2 environment has the following libraries installed:
*   **ROS 2 Distribution**: Humble (or newer)
*   **Point Cloud Library (PCL)**: `libpcl-dev`
*   **Eigen3**: Linear algebra library (included with ROS 2 perception packages)
*   **OpenMP**: For CPU loop parallelization
*   **patchworkpp**: ground segmentation library (build from the local workspace directory)
*   **ROS Packages**: `rclcpp`, `rclcpp_components`, `sensor_msgs`, `visualization_msgs`, `geometry_msgs`, `pcl_conversions`, `pcl_ros`, `tf2`, `tf2_ros`, `tf2_eigen`.

---

## 3. Build & Run Instructions

### Step 1: Compile the Workspace
Inside your workspace, run colcon build with release optimizations:
```bash
# Clean build with Release flags
colcon build --packages-up-to lidar_perception --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install
```

### Step 2: Source the Setup Script
```bash
source install/setup.zsh
```

### Step 3: Launch the Perception Pipeline
Use the launch script to configure parameter overrides (e.g., changing the ground remover type or enabling/disabling deskewing):
```bash
ros2 launch lidar_perception production_ready.launch.py \
    use_deskewing:=true \
    ground_remover_type:=patchworkpp \
    clustering_algorithm:=grid
```

### Step 4: Run Benchmarks and Analysis (Optional)
To record the times of every phase and plot by how much the deskewing moves the points (this is not a measure of its quality, see [Benchmarking](docs/benchmarking.md)):
```bash
# Play a bag and write log_profiler/profiler_my_run.json when stopped
ros2 launch lidar_perception foxglove_replay.launch.py bag:=<bag> profile_name:=my_run
    
# Once finished, plot every run saved in log_profiler/
python3 src/Lidar_based_Cone_Detection/scripts/plot_deskew_metrics.py
```

---

The defaults of every parameter are in [config/lidar_perception.yaml](config/lidar_perception.yaml), and each one is
also a launch argument. The extrinsics are in `lidar_camera_calibration/config/extrinsics.yaml`.

| Topic | Type | Content |
| :--- | :--- | :--- |
| `/lidar_points`, `/zed/zed_node/imu/data`, `/tf` (in) | | scan, IMU, odometry |
| `/perception/cones` | `PointCloud2` | position of every cone |
| `/perception/cone_points` | `PointCloud2` | points of every cone, intensity = cone number |
| `/perception/obstacles` | `PointCloud2` | every non-ground point |
| `/perception/cones_vis`, `/perception/lidar_viz` | | only with `debug:=true` |

In the skidpad bag of 22 March 2026 the LiDAR is mounted backwards: use `yaw_deg:=180.0`.

---

## 4. Documentation Index
Detailed theoretical derivations and implementation notes can be found in:
*   **[Pipeline Architecture](docs/architecture.md)**: Sequential data flow, frame sync, and diagrams.
*   **[Motion Compensation & Deskewing](docs/deskewing.md)**: Physics of rotating LiDAR distortion, lever-arm rotation, and kinematic corrections.
*   **[Ground Segmentation](docs/filtering.md)**: Slope-based, bin-based, and Patchwork++ details.
*   **[Spatial Clustering](docs/clustering.md)**: Grid BFS, DBSCAN, HDBSCAN, Euclidean, Depth-Image, and Voxel CC.
*   **[Geometric Estimation](docs/estimation.md)**: PCA dimensional checks and classification rules.
*   **[Parameters Guide](docs/parameters.md)**: Hyperparameter specifications and configurations.
*   **[Benchmarking](docs/benchmarking.md)**: How to measure latency and quality of the deskewing, with the results.
*   **[Concurrency, Threading & OpenMP](docs/concurrency_and_parallelism.md)**: Multithreaded ROS node wrapper, asynchronous visualization bridge, and OpenMP loop-level optimizations.
