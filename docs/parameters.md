# System Parameter Specification and Configuration Guide

This document lists and defines all ROS 2 parameters used to configure the LiDAR perception pipeline. The defaults are in [config/lidar_perception.yaml](../config/lidar_perception.yaml), which prevails if this page differs. Every parameter is also an argument of `production_ready.launch.py`.

---

## 1. Global & Preprocessing Parameters

| Parameter | Default | Unit | Description |
| :--- | :--- | :--- | :--- |
| `clustering_algorithm` | `"grid"` | - | Clustering method: `"grid"`, `"euclidean"`, `"dbscan"`, `"hdbscan"`, `"depth"`, `"voxel"`. |
| `ground_remover_type` | `"patchworkpp"` | - | Ground segmentation method: `"patchworkpp"`, `"slope_based"`, `"bin_based"`. |
| `sensor_z` | `-0.52` | m | Mounting height of the LiDAR sensor relative to the ground plane. |
| `max_range` | `25.0` | m | Maximum radial distance from the sensor for object detection. |
| `min_cluster_size` | `2` | points | Minimum number of points required to form a valid object cluster. |
| `max_cluster_size` | `300` | points | Maximum number of points allowed in a valid object cluster. |
| `remove_duplicate_returns` | `true` | - | Drops the second return when it is identical to the first (dual-return mode). |
| `use_voxel_filter` | `false` | - | If true, downsamples the deskewed obstacles using a PCL voxel grid filter. |
| `voxel_size` | `0.02` | m | Leaf size of the isotropic voxel grid filter. |
| `debug` | `false` | - | Publishes the markers and the full cloud for visualisation. |
| `log_dir` | `"log_profiler/"`| - | Output folder path for offline diagnostic JSON/CSV reports. |
| `profile_name` | `"default"` | - | Unique prefix naming key for saved log runs. |
| `log_clusters` | `false` | - | Saves the features of every cluster in a CSV file for parameter tuning. |

---

## 2. Ground Segmentation Specific Parameters

### 2.1 Patchwork++
| Parameter | Default | Unit | Description |
| :--- | :--- | :--- | :--- |
| `pw_num_iter` | `3` | - | Number of concentric zone iterations. |
| `pw_th_dist` | `0.02` | m | Distance threshold for flat ground points classification. |
| `pw_th_seeds` | `0.02` | m | Threshold for initial ground seeds collection. |
| `pw_th_dist_v` | `0.1` | m | Vertical zone height variance threshold. |
| `pw_th_seeds_v` | `0.02` | m | Zone seeds threshold for vertical variance sectors. |
| `pw_min_range` | `0.5` | m | Minimum inner radius boundary. |
| `pw_uprightness_thr` | `0.707` | - | Normal vector cosine threshold for terrain tilt. |
| `pw_enable_RNR` | `true` | - | Enables Reflected Noise Removal (drops low-intensity returns). |
| `pw_enable_TGR` | `true` | - | Enables Temporal Ground Reversion. |

### 2.2 Slope-Based
| Parameter | Default | Unit | Description |
| :--- | :--- | :--- | :--- |
| `slope_max_slope` | `0.08` | dz/dr | Maximum radial gradient incline slope. |
| `slope_max_z_diff` | `0.05` | m | Maximum vertical drop variance. |
| `slope_initial_threshold`| `0.05` | m | Core base distance threshold. |
| `slope_segments` | `360` | segments | Angular division resolution. |

### 2.3 Bin-Based
| Parameter | Default | Unit | Description |
| :--- | :--- | :--- | :--- |
| `bin_local_threshold` | `0.02` | m | Relative height difference limit in bins. |
| `bin_hard_cutoff` | `-0.47` | m | Absolute base height ceiling cutoff. |
| `bin_segments` | `500` | segments | Radial polar grid segments. |
| `bin_bins` | `500` | bins | Concentric divisions per segment. |

---

## 3. Clustering Specific Parameters

| Parameter | Default | Unit | Description |
| :--- | :--- | :--- | :--- |
| `grid_resolution` | `0.12` | m | Spatial resolution (cell dimensions) for grid clustering. |
| `euclidean_tolerance` | `0.35` | m | Search radius tolerance for Euclidean KD-Tree extraction. |
| `dbscan_eps` | `0.30` | m | Search radius (Epsilon) parameter for DBSCAN. |
| `dbscan_min_pts` | `3` | points | Core point minimum density requirement for DBSCAN. |
| `hdbscan_min_pts` | `5` | points | Minimum neighborhood point density constraint for HDBSCAN. |
| `hdbscan_alpha` | `0.02` | 1/m | Reduction of the core distance with range. |
| `hdbscan_max_dist` | `0.30` | m | Longest edge inside a cluster. |
| `voxel_grid_size` | `0.02` | m | Isotropic leaf sizing for voxel components grouping. |
| `depth_theta_thr` | `10.0` | deg | Angle threshold for range-image topological BFS grouping. |

---

## 4. Estimation & PCA Classification Parameters

| Parameter | Default | Unit | Description |
| :--- | :--- | :--- | :--- |
| `pca_max_linearity` | `0.88` | - | Maximum allowed PCA linearity feature value (rejects flat bars). |
| `pca_max_linearity_large` | `0.94` | - | The same limit for objects with the size of a large orange cone (0.40-0.56 m high, at most 0.32 m wide, at least 20 points). |
| `pca_max_planarity` | `0.80` | - | Maximum allowed PCA planarity feature value (rejects panels). The code adds 0.1. |
| `pca_min_scatter` | `0.02` | - | Minimum allowed 3D scattering value (cone bulk requirement). The code multiplies it by 0.3. |
| `pca_min_verticality` | `0.65` | - | Minimum verticality threshold (alignment along Z-axis). |
| `rule_min_height` | `0.10` | m | Minimum allowed physical object height. |
| `rule_max_height` | `0.80` | m | Maximum allowed physical object height (Formula Student large limit). |
| `rule_base_min_width` | `0.10` | m | Minimum bounding box width at base. |
| `rule_max_width` | `0.50` | m | Maximum allowed bounding box width. |
| `rule_dynamic_width_decay`| `0.005`| m/m | Rate of width constraint decay per meter of range. |
| `rule_min_points_at_10m` | `5` | points | Point density floor constraint normalized to 10m range. |
| `rule_min_points_cap` | `60` | points | Maximum point constraint cap at close distance. |
| `rule_min_intensity` | `5.0` | - | Minimum average intensity of returned points. |

---

## 5. Merging & Deskewing Parameters

| Parameter | Default | Unit | Description |
| :--- | :--- | :--- | :--- |
| `merge_dist` | `0.25` | m | Volumetric merging distance for unifying fragmented components. |
| `tracking_match_dist` | `0.45` | m | Spatial aggregation search radius (unweighted spatial mean). |
| `use_deskewing` | `true` | - | Enables point-wise ego-motion compensation. |
| `deskew_use_translation` | `true` | - | If false, only the rotation is compensated. |
| `imu_topic` | `"/zed/zed_node/imu/data"` | - | IMU sensor subscription topic name. |
| `imu_frame` | `"zed_imu_link"` | - | TF frame ID of the IMU sensor. |
| `camera_optical_frame` | `"zed_left_camera_frame_optical"` | - | Frame of the camera the extrinsics refer to. |
| `extrinsic_rotation` | from `extrinsics_file` | - | LiDAR to camera rotation, 9 values by rows. Without launch file: nominal mounting, axes aligned. |
| `extrinsic_translation`| from `extrinsics_file` | m | LiDAR to camera translation. |
| `roll_deg` | `0.0` | deg | Manual correction about the LiDAR x axis. Zero after a calibration. |
| `pitch_deg` | `0.0` | deg | Manual correction about the LiDAR y axis. |
| `yaw_deg` | `0.0` | deg | Manual correction about the LiDAR z axis. `180.0` for the skidpad bag of 22 March. |
| `world_up_axis` | `"z"` | - | Vertical axis of `odom` and `map`. |
