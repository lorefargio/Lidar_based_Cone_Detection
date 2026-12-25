# Performance Benchmarking and Metric Analysis

## Methodology
To validate the real-time suitability of the perception pipeline, we employ a multi-variate benchmarking framework. Unlike standard testing, our focus is on **Deterministic Latency** and **P99 Stability**.

### Core Metrics

#### 1. P99 (99th Percentile) Latency
In autonomous racing, the "Average Latency" is a misleading metric. A single frame exceeding the scan period (50 ms at 20 Hz, 100 ms at 10 Hz) can cause a loss of control at high speeds. We prioritize P99 analysis to ensure that 99% of processed frames respect the real-time constraints.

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
consistency of the cones between scans. `scripts/evaluate_deskewing.py` aligns the centres of the cones of a scan with
those of 5 scans (0.5 s) before, with a rigid motion estimated from the cones themselves, and takes the RMS distance of the pairs.
Median over the scans:

| Bag | New | Deskewing off | Old version |
| :--- | :---: | :---: | :---: |
| Acceleration, 15 April (169 scans) | **1.70 cm** | 2.59 cm | 2.20 cm |
| Acceleration, above 5 m/s (14 scans) | **2.06 cm** | 3.70 cm | 2.16 cm |
| Skidpad, 22 March (about 120 scans) | **2.5-2.7 cm** | 3.04 cm | 3.14 cm |

New and off: 25 December 2026, in 4 and 2 replays; the range is given when they differ. Old version (commit `0784a4e`):
one replay on 24 December. On the acceleration bag above 5 m/s the difference from the old version is within the noise. On the
skidpad above 5 m/s the deskewing brings no clear gain: 2.91-2.94 cm in three replays and 2.53 cm in one, 2.91 cm without.

## Latency
Median of the whole scan 8.0 ms at 10 Hz (acceleration) and 4.6 ms at 20 Hz (skidpad). The P99 changes a lot between
identical replays, 11-20 ms and 7-10 ms, because the computer was in use by other programs: compare P99 values only between runs made in
the same conditions. Logs in `results/20261225/` of the workspace.

## Result Interpretation
*   **Bar Charts (Breakdown)**: Mean of each phase. In the P99 chart the bars are side by side: the P99 of the phases cannot be summed. Identifies the bottleneck phase (e.g., if DBSCAN dominates the total time).
*   **Faceted Stability**: Monitors "Cones Detected" over time. A stable algorithm should show minimal flickering in count between consecutive frames.
