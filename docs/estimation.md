# Geometric Estimation and Cone Classification

The estimation module ([cone_estimator.cpp](../src/estimation/cone_estimator.cpp)) evaluates candidate clusters $`\mathcal{C}_k`$ using rule-based dimensions and Principal Component Analysis (PCA) shape features to classify them as verified cones.

---

## 1. Mathematical Principal Component Analysis (PCA)

PCA analyzes the spatial distribution of points in the cluster to construct its 3D bounding geometry.

### 1.1 Covariance Matrix
For a cluster of $`N`$ points $`\{p_1, \dots, p_N\}`$, we compute the 3D centroid:
$$
\bar{p} = \frac{1}{N} \sum_{i=1}^N p_i
$$

The $`3 \times 3`$ spatial covariance matrix $`\mathbf{C}`$ is:
$$
\mathbf{C} = \frac{1}{N} \sum_{i=1}^N (p_i - \bar{p})(p_i - \bar{p})^T
$$

Using a direct Eigen-solver, we compute the eigenvalues sorted in ascending order:
$$
\lambda_0 \leq \lambda_1 \leq \lambda_2
$$

### 1.2 Geometric Shape Features
The normalized eigenvalues are used to define the cluster's geometric characteristics:
*   **Linearity ($`L`$)**: Measures the extension along a single 1D axis. High linearity indicates posts, poles, or thin barrels.
    $$
    L = \frac{\lambda_2 - \lambda_1}{\lambda_2}
    $$
*   **Planarity ($`P`$)**: Measures the extension along a 2D plane. High planarity indicates walls, fencing, or asphalt surfaces.
    $$
    P = \frac{\lambda_1 - \lambda_0}{\lambda_2}
    $$
*   **Scattering ($`S`$)**: Measures the omnidirectional 3D volume. Traffic cones exhibit a volumetric shape, requiring a minimum scattering floor.
    $$
    S = \frac{\lambda_0}{\lambda_2}
    $$
*   **Verticality ($`V`$)**: Measures how aligned the cluster's principal axis is with the world vertical axis (gravity direction).

---

## 2. Rule-Based Validation Pipeline

A candidate cluster is validated as a cone if it satisfies the following checks, in this order. The name of the first one that fails is the `rejection_reason` in the CSV of `log_clusters`:

```mermaid
graph TD
    A[Cluster Candidate] --> B{Rough size: EARLY_AABB}
    B -- "Height from 0.8 min to 1.2 max, width up to 1.5 max" --> C{Density: POINT_COUNT}
    C -- "Points >= 85% of the expected ones, or very regular shape" --> D{LOW_INTENSITY}
    D -- "Avg intensity >= min" --> E{PCA_LINEARITY, PCA_PLANARITY, PCA_SCATTER}
    E -- "L, P, S within limits" --> F{VERTICALITY}
    F -- "V >= min" --> G{HEIGHT_LIMIT, WIDTH_LIMIT}
    G -- "Exact limits" --> H{ASPECT_RATIO, SYMMETRY}
    H --> I[Validated Cone]
```

Some limits have a margin with respect to the parameter:

*   **Points**: 15% fewer than expected are accepted; any number, if verticality is above 0.85 and symmetry below 1.5.
*   **Planarity**: the limit is `pca_max_planarity` + 0.1.
*   **Scattering**: the limit is `pca_min_scatter` x 0.3.

### 2.1 Range-Dependent Point Density
Because laser beams diverge, the number of returned points decreases quadratically with distance.
To prevent dropping distant cones, the minimum point count threshold is dynamically scaled with range $`r`$:
$$
\text{Expected Points}(r) = \min\left( P_{\text{cap}}, \max\left(3, P_{\text{norm}} \times \left(\frac{10.0}{r}\right)^2 \right)\right)
$$

where $`P_{\text{cap}}`$ limits the threshold at short range (`rule_min_points_cap`) and $`P_{\text{norm}}`$ is the normal density expectation at 10 meters (`rule_min_points_at_10m`).

### 2.2 Reflective Intensity Filtering
Regulation Formula Student cones are wrapped in highly reflective retroreflective tape. The average intensity of the cluster's returns must satisfy:
$$
\bar{\mathcal{I}} \geq I_{\text{threshold}}
$$

where $`I_{\text{threshold}}`$ is the minimum allowed intensity (`rule_min_intensity`). This effectively separates cones from dark objects, ground clutter, or non-reflective barriers.

### 2.3 Large Orange Cones
A large orange cone is 0.5 m high and its visible part about 0.2 m wide: its linearity is 0.88-0.92, above the limit that
rejects posts and legs. Objects of that size use `pca_max_linearity_large` instead. With one limit for every object, no large
cone closer than 9 m was detected in the April bag.

### 2.4 Touching Cones
A fallen cone that touches a standing one gives a single cluster, about 0.47 m wide and 0.28 m high, with a horizontal main
axis: the verticality check rejects both. `ConeEstimator::split()` divides these clusters in two (2-means on the ground
plane) and keeps the halves that pass all the checks above and look like an upright cone. The fallen cone usually does not
pass: its position comes from the camera, in `lidar_camera_fusion`.

| Cones with a class closer than 9 m, April bag | Before | After |
| :--- | :---: | :---: |
| Large orange, seen by the LiDAR | 0 / 32 | 32 / 32 |
| Yellow | 676 / 744 | 735 / 745 |
| Blue | 136 / 147 | 141 / 147 |
| Fallen | 0 / 17 | 1 / 17 |

The two rules add 280 detections inside the image and within 20 m: the camera confirms 257 of them. The limits were chosen on this
same bag. On the skidpad bag they add 12 detections out of about 10000.

---

## 3. Spatial Aggregation & Duplicate Suppression

After classification, the pipeline runs a spatial grouping step to merge overlapping or redundant detections (e.g. from edge splits).

*   **Logic**: Candidates within a gating distance `tracking_match_dist` (0.45m) are grouped together.
*   **Averaging**: The final reported position $`(x, y, z)`$ is computed as the arithmetic mean of all matched candidates:
    $$
    x_{\text{final}} = \frac{1}{M}\sum_{j=1}^M x_j, \quad y_{\text{final}} = \frac{1}{M}\sum_{j=1}^M y_j, \quad z_{\text{final}} = \frac{1}{M}\sum_{j=1}^M z_j
    $$
    This stabilizes coordinate reporting and prevents the reported centroids from jumping between voxel cell boundaries.
