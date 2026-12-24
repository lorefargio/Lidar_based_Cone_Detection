#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <optional>
#include <vector>

#include "utils/imu_buffer.hpp"

namespace lidar_perception {

/// Orientation of the LiDAR in the gravity-aligned world frame, at the time it was measured.
struct StampedRotation {
    uint64_t ts_ns = 0;
    Eigen::Quaterniond q_world_lidar = Eigen::Quaterniond::Identity();
};

/// Velocity of the LiDAR origin in the world frame, at the time it was measured.
struct StampedVelocity {
    uint64_t ts_ns = 0;
    Eigen::Vector3d v_world = Eigen::Vector3d::Zero();
};

/**
 * @class Deskewer
 * @brief ROS-free motion compensation of a rotating-LiDAR scan.
 *
 * The IMU is integrated around the target time t0 to obtain, for every instant t of the sweep,
 * the pose (q(t), p(t)) of the LiDAR in the LiDAR frame at t0. A point measured at t then becomes
 *
 *     p' = q(t) * p + p(t)
 *
 * The only reference point is the LiDAR origin: velocity and acceleration both refer to it.
 * The specific force f measured by the IMU gives the kinematic acceleration as a = R f + g.
 */
class Deskewer {
public:
    struct Config {
        Eigen::Vector3d gravity_world = Eigen::Vector3d(0.0, 0.0, -9.80665);
        bool use_translation = true;      ///< If false, only the rotation is compensated.
        double max_imu_gap_s = 0.10;      ///< No compensation if the closest sample to t0 is older than this.
        double max_prior_age_s = 0.25;    ///< Rotation/velocity priors farther than this from t0 are ignored.
    };

    Deskewer() = default;
    explicit Deskewer(const Config& config) : config_(config) {}

    /**
     * @brief Sets the static pose of the IMU in the LiDAR frame.
     */
    void setImuExtrinsics(const Eigen::Matrix3d& R_lidar_imu, const Eigen::Vector3d& t_lidar_imu);

    /**
     * @brief Integrates the IMU over the sweep.
     * @param target_ts_ns Time t0 the scan is moved to.
     * @param begin_ts_ns,end_ts_ns Time span of the points.
     * @param imu Time-ordered samples (see ImuBuffer::getWindow).
     * @param rotation,velocity Priors, possibly measured shortly before or after t0. Without either
     *        of them the translation cannot be recovered and only the rotation is compensated.
     * @return false if the IMU data does not cover t0. transform() is then the identity.
     */
    bool computeTrajectory(uint64_t target_ts_ns, uint64_t begin_ts_ns, uint64_t end_ts_ns,
                           const std::vector<ImuData>& imu,
                           const std::optional<StampedRotation>& rotation,
                           const std::optional<StampedVelocity>& velocity);

    /**
     * @brief Moves a point measured at ts_ns to the target time. Thread-safe after computeTrajectory().
     */
    Eigen::Vector3d transform(const Eigen::Vector3d& point, uint64_t ts_ns) const;

    bool isTranslationCompensated() const { return translation_active_; }

private:
    struct Pose {
        uint64_t ts_ns;
        Eigen::Quaterniond q;
        Eigen::Vector3d p;
        Eigen::Vector3d v;
    };

    Pose interpolate(uint64_t ts_ns) const;

    Config config_;
    Eigen::Matrix3d R_lidar_imu_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d r_imu_lidar_ = Eigen::Vector3d::Zero();  ///< IMU -> LiDAR origin, in LiDAR axes.
    std::vector<Pose> trajectory_;
    bool translation_active_ = false;
};

} // namespace lidar_perception
