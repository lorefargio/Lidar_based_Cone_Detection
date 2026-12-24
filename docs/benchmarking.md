# Performance Benchmarking and Metric Analysis

## Methodology
To validate the real-time suitability of the perception pipeline, we employ a multi-variate benchmarking framework. Unlike standard testing, our focus is on **Deterministic Latency** and **P99 Stability**.

### Core Metrics

#### 1. P99 (99th Percentile) Latency
In autonomous racing, the "Average Latency" is a misleading metric. A single frame exceeding the 50ms budget can cause a loss of control at high speeds. We prioritize P99 analysis to ensure that 99% of processed frames respect the real-time constraints.

#### 2. PDF (Probability Density Function) Analysis
We use Kernel Density Estimation (KDE) to visualize the jitter distribution. A narrow "peak" indicates a stable, predictable system, while multiple peaks or heavy tails suggest cache misses, OS scheduling interference, or $O(N \log N)$ complexity bottlenecks.

#### 3. Faceted Distribution Grid
Our plotting utility generates separate distribution charts for each algorithm configuration. This allows for a granular comparison of how different ground segmentation and clustering strategies impact the end-to-end P99.

## Experimental Setup
1.  **Environment**: Release build. Close other programs: the threads are not isolated.
2.  **Dataset**: The same bag for every configuration, for example `20260322_Skidpad_Fusion` (corners) or `20260415_Acceleration_Fusion_Synced` (speed).
3.  **Command**: `scripts/run_benchmarks.sh <bag>`, then `PERCEPTION_LOG_DIR=<results> python3 scripts/plot_metrics.py`.
4.  **Validation**: Synchronized visualization in Foxglove.

## Quality of the deskewing
The displacement logged in the JSON says how much the points were moved, **not** whether they were moved correctly: the
old version had large displacements and gave worse clouds than no deskewing at all. The useful measure is the
consistency of the cones between scans. Median distance of the cone points from the same cone in the previous scans,
after motion compensation with the odometry:

| Bag | Scans | New | Deskewing off | Old version |
| :--- | :---: | :---: | :---: | :---: |
| Acceleration, 15 April | 5 | **1.71 cm** | 2.30 cm | 2.20 cm |
| Acceleration, above 5 m/s | 5 | **1.95 cm** | 3.68 cm | 2.16 cm |
| Skidpad, 22 March | 5 | **2.56 cm** | 2.74 cm | 3.14 cm |

## Result Interpretation
*   **Bar Charts (Breakdown)**: Mean of each phase. In the P99 chart the bars are side by side: the P99 of the phases cannot be summed. Identifies the bottleneck phase (e.g., if DBSCAN dominates the total time).
*   **Faceted Stability**: Monitors "Cones Detected" over time. A stable algorithm should show minimal flickering in count between consecutive frames.
