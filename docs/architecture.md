# Pipeline Architecture and High-Level Workflow

This document provides a high-level overview of the LiDAR perception pipeline, detailing the data flow from raw sensor input to semantic cone detections.

## System Overview

The pipeline is designed as a sequential execution model, optimized for deterministic latency and real-time control (the budget is one scan period: 100 ms in the acceleration bags, recorded at 10 Hz, and 50 ms in the skidpad ones, at 20 Hz).

```mermaid
graph TD
    A[Raw PointCloud2] --> B[Pre-processing / Truncation]
    B --> C[Deskewing]
    C --> D[Ground Removal]
    D --> V[Voxel Filter, optional]
    V --> E[Clustering]
    E --> F[Cluster Merging]
    F --> G[Cone Estimation]
    G --> H[Spatial Aggregation]
    H --> I[Final Markers]

    subgraph "Phase 1: Stabilization"
        B --> C
    end

    subgraph "Phase 2: Grouping"
        E -- "Gated Proximity" --> F
    end

    subgraph "Phase 3: Classification"
        G --> H
    end
```

### Stage Descriptions

1.  **Pre-processing / Truncation**: Alignment of the stamps to the clock of the IMU, removal of identical dual returns (47-49% of the points within 25 m, with this driver configuration), then rapid point-wise spatial truncation and blind-spot removal to clean raw sensor data safely before motion compensation. Because this is point-wise, it does not aggregate or blur points.
2.  **Deskewing**: IMU integration to compensate for sensor motion during the sweep. It must run on raw points, before any downsampling.
3.  **Ground Removal**: Binary segmentation of the environment into traversable surface and obstacle candidates (using Patchwork++ or Slope Analysis).
4.  **Voxel Filter**: Optional downsampling of the obstacle points (`use_voxel_filter`, off by default).
5.  **Clustering**: Spatial grouping of obstacle points into candidate clusters.
6.  **Cluster Merging**: Geometric unification of fragmented clusters. Candidates within **0.25m** are merged to form a single volumetric object, improving detection stability for sparse returns.
7.  **Cone Estimation**: Geometric validation using PCA-derived features (linearity, planarity, scattering) and dynamic thresholds with soft-pass logic.
8.  **Spatial Aggregation**: Position averaging across nearby candidates (unweighted NMS equivalent) to ensure stable output.
9.  **Final Markers**: Asynchronous publication of visualization markers and semantic point clouds for fusion.
