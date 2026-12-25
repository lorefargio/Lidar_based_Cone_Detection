# Concurrency, Threading, and OpenMP Parallelism

To operate within one scan period (50 ms at 20 Hz, 100 ms at 10 Hz), this node implements a hybrid concurrency architecture. It combines **multi-threaded asynchronous task offloading** (Active Object pattern) with **loop-level data parallelism** (OpenMP).

---

## 1. Multi-Threaded Architecture (Who Does What?)

The perception node orchestrates execution across **two primary concurrent execution contexts** to prevent I/O blocking and visualization serialization from stalling the real-time control loop:

```mermaid
graph TD
    subgraph "ROS Executor / Main Thread"
        A[LiDAR Topic Subscriber] -->|fromROSMsg| B(Pre-processing)
        B --> C[PerceptionPipeline Facade]
        C --> M[Copy the results, build the markers if debug]
        M -->|Enqueue| D{Thread-Safe Queue}
    end

    subgraph "Visualization worker Thread (Active Object)"
        D -->|cv.wait| E[VisualizationBridge]
        E -->|Only with debug| F[RViz marker Publisher]
        E -->|Convert to ROS| G[PointCloud2 Publishers]
    end

    subgraph "IMU Callback / Executor Thread"
        H[IMU Topic Subscriber] -->|addImuData| I[ImuBuffer, thread-safe]
    end
```

### 1.1 The Main Thread (ROS 2 Executor)
*   **Role**: Handles high-bandwidth LiDAR message subscription, point timestamp synchronization, and sequential pipeline execution.
*   **Task Flow**:
    1.  Receives raw point cloud via `/lidar_points`.
    2.  Aligns LiDAR clocks dynamically.
    3.  Runs the `PerceptionPipeline` (preprocessing, deskewing, segmentation, clustering, estimation, aggregation).
    4.  Copies the results and pushes them to the `VisualizationBridge` queue. With `debug:=true` it also builds the markers (cylinders and distance labels) here.
*   **Design Rule**: This thread does not convert the output clouds to ROS messages and does not publish them.

### 1.2 The Visualization Worker Thread (`VisualizationBridge`)
*   **Role**: Serializes and publishes the outputs, to prevent main-thread latency spikes.
*   **Task Flow**:
    1.  Blocks on a condition variable `cv_` waiting for new results in the queue.
    2.  Converts the clouds (cones, cone points, obstacles, and the full cloud with `debug:=true`) to ROS PointCloud2 messages.
    3.  Publishes every topic.
*   **Thread Safety**: Mutual exclusion is enforced using `std::mutex` and `std::unique_lock` on the task queue. The queue holds 3 scans: when publishing is too slow the oldest ones are dropped, because stale detections are worse than missing ones.

### 1.3 IMU Data Ingestion
*   **Role**: Non-blocking buffering of the IMU readings (about 100 Hz from the ZED in the recorded bags).
*   **Interaction**: The IMU callback runs on the ROS executor pool, extracting linear acceleration and angular velocity and pushing them into the `ImuBuffer`, protected by a mutex held only for the copy. The stamps are also the reference of the clock alignment.

---

## 2. OpenMP Loop-Level Parallelism (The Mission of OpenMP)

While the multi-threaded structure handles *task-level* concurrency, **OpenMP** is employed for *data-level* loop parallelization. The mission of OpenMP is to distribute high-overhead coordinate transformations over multiple CPU cores.

### 2.1 Parallel Timestamp Extraction & Alignment
During data conversion in `convertAndPreprocess`, we map raw absolute point timestamps to the aligned system clock domain. With over 20,000 raw points, we run this in parallel:
```cpp
#pragma omp parallel for schedule(static)
for (int i = 0; i < points_num; ++i) {
    // Read raw fields, extract time, align, and store in p.timestamp
}
```
*   **Static Scheduling**: Since every point requires the same arithmetic operations, `schedule(static)` partitions the array evenly across cores, minimizing scheduling overhead.

### 2.2 Parallel Point-Wise Deskewing with Reductions
The trajectory of the LiDAR during the scan (IMU integration, lever arm, velocity) is computed once, before the loop. Inside the loop every point is only moved by the motion between its time and the target one, so `transform()` has no shared state.

To measure the displacement without introducing thread synchronization locks, we use **OpenMP reductions**:
```cpp
#pragma omp parallel for schedule(static) reduction(+:sum) reduction(max:max)
for (int i = 0; i < n; ++i) {
    auto& p = cloud.points[i];
    const Eigen::Vector3d before(p.x, p.y, p.z);
    const Eigen::Vector3d after = deskewer_.transform(before, static_cast<uint64_t>(p.timestamp * 1e9));
    const double shift = (after - before).norm();
    sum += shift;
    max = std::max(max, shift);
    // the point is overwritten with `after`
}
```
*   **Why Reductions?** 
    Normally, writing to `sum` or `max` from multiple threads would cause a race condition, requiring slow mutex locks.
    The `reduction` clause tells the compiler to allocate thread-local copies of these variables. At the end of the loop, the local values are combined (summed for `+`, maximized for `max`) back to the parent variables in a lock-free, thread-safe manner.

---

## 3. Summary of Concurrency Benefits

*   **Asynchronous output**: Serialization and publishing do not delay the callback of the LiDAR.
*   **Multi-core Speedup**: With 4 threads instead of 1 the median time of the deskewing goes from 0.89 to 0.60 ms at 10 Hz (**1.5x**) and from 0.48 to 0.37 ms at 20 Hz. The conversion does not get faster: the parallel loop is a small part of it. The whole scan takes 8 ms at 10 Hz. Measured in Docker on an Apple M2 Pro in use by other programs.
*   **Determinism**: No allocations in the parallel loops, and a slow subscriber cannot stall the pipeline.
