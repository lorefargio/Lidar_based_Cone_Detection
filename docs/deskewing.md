# Motion Compensation and LiDAR Deskewing

This document explains the physics of motion distortion in mechanical rotating LiDARs (like the Hesai Pandar 40P) and provides the mathematical and implementation details of the deskewing module.

---

## 1. The Physics of Motion Distortion

### Mechanical Rotating LiDAR Mechanics
A rotating LiDAR (e.g. Hesai Pandar 40P) consists of a vertical array of 40 laser emitters/receivers that spin mechanically around the Z-axis by 360 degrees to scan the environment. 
*   **Sweep Duration ($`T_{\text{sweep}}`$)**: The spin is not instantaneous. At a spin frequency of **10Hz**, a full rotation takes **100ms** ($0.10\text{ s}$). At **20Hz**, it takes **50ms** ($0.05\text{ s}$).
*   **Temporal Offset ($`dt`$)**: Points at the beginning of the rotation (azimuth 0°) and points at the end of the rotation (azimuth 359°) are captured up to 100ms apart.

### The Effect of Ego-Motion
When the autonomous car is moving, the sensor frame changes position and orientation during the sweep. For a car driving at **10 m/s** (~36 km/h) and cornering with an angular velocity of **1.0 rad/s** (~57°/s):
*   **Translational Shift**: The vehicle travels $10 \text{ m/s} \times 0.10\text{ s} = 1.0\text{ meter}$ during a single scan.
*   **Rotational Shift**: The sensor frame rotates $1.0\text{ rad/s} \times 0.10\text{ s} = 0.10\text{ rad}$ (~5.7°) during the scan.

This causes **skewing** (point cloud shearing and stretching). For example:
*   A circular traffic cone (22.8cm width) will appear sheared, elongated (aspect ratio distorted), or split into duplicate objects.
*   Straight track barriers will appear curved.
*   Downstream Principal Component Analysis (PCA) will fail to recognize the cone's geometry, leading to false rejections.

---

## 2. Mathematical Formulation

The scan is moved to a target time $`t_0`$. For each instant $`t`$ of the sweep the trajectory gives the rotation
$`\mathbf{q}(t)`$ and the position $`\mathbf{p}(t)`$ of the LiDAR, expressed in the LiDAR frame at $`t_0`$, and a point
measured at $`t`$ becomes

$$
p' = \mathbf{q}(t) \, p + \mathbf{p}(t)
$$

There is one reference point, the origin of the LiDAR: position, velocity and acceleration all refer to it.

### 2.1 Rotation
The angular velocity of the IMU is rotated to the LiDAR axes with $`\mathbf{R}_{\text{lidar,imu}}`$ and integrated forwards and
backwards from $`t_0`$, where the sample is interpolated. `zed_imu_link` has body axes (x forward, y left, z up), not the
axes of an optical frame; the rotation comes from TF combined with the LiDAR-camera extrinsics.

### 2.2 Translation
An accelerometer measures the specific force $`f`$: at rest it reads $`+g`$ upwards. The acceleration of the IMU in the
world frame (z up, $`\mathbf{g} = [0, 0, -9.81]`$) is

$$
\mathbf{a}_{\text{imu}} = \mathbf{R} f + \mathbf{g}
$$

The LiDAR is at $`\mathbf{r}`$ from the IMU, so its acceleration also has the centripetal term
$`\mathbf{\omega} \times (\mathbf{\omega} \times \mathbf{r})`$. Position and velocity are integrated from $`t_0`$, with an initial
velocity from the odometry.

### 2.3 Initial velocity
A least-squares line through the poses of the odometry that are really in the TF buffer around $`t_0`$. If they are missing
or too old the translation is not compensated, and only the rotation is.

---

## 3. Implementation

```mermaid
graph TD
    A[Incoming Cloud] --> B[Point times: ns, us, ms or s, absolute or relative]
    B --> C[ClockAligner: LiDAR clock to IMU clock]
    C --> D[TransformManager: orientation and velocity from TF]
    D --> E[Deskewer: integrates the IMU over the sweep]
    E --> F[OpenMP loop: p' = q p + p]
```

*   **`Deskewer`** ([deskewer.hpp](../include/utils/deskewer.hpp)) has no ROS dependencies; `test/test_deskewer.cpp` checks it on a
    parked car, a pure rotation, a constant velocity and synthetic trajectories.
*   **`ClockAligner`** estimates the offset between the clocks from the stamps of the IMU, never from the clock of the PC,
    and starts again after a jump. On the April bag 15 ms remain, compensated in the fusion by `timeshift_ms`.
*   **Metrics**: the displacement of the points is saved in the JSON profile. It is not a measure of quality: see
    [benchmarking.md](benchmarking.md).

`deskew_use_translation:=false` compensates the rotation only; `use_deskewing:=false` disables the module.
