#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "utils/deskewer.hpp"

namespace lidar_perception {

/**
 * @class TransformManager
 * @brief TF access needed by the deskewing stage: vehicle pose, velocity and IMU mounting.
 *
 * Lookups that cannot be answered return std::nullopt. No function silently replaces a missing
 * transform with the identity or a pose from the future with the latest one.
 */
class TransformManager {
public:
    /**
     * @param rot,trans LiDAR -> camera optical extrinsics (row-major 3x3 and metres), p_cam = R p_lidar + t.
     * @param roll_deg,pitch_deg,yaw_deg Manual correction applied on the LiDAR side: R = R_ext * Rz Ry Rx.
     */
    TransformManager(const rclcpp::Clock::SharedPtr& clock,
                     const std::vector<double>& rot,
                     const std::vector<double>& trans,
                     double roll_deg, double pitch_deg, double yaw_deg,
                     const std::string& camera_optical_frame);

    /// Adds the LiDAR extrinsics and, only where the ZED wrapper does not publish them, the ZED static links.
    void ensureStaticTransforms(const std::string& lidar_frame);

    /// "odom" if it exists, otherwise "map".
    std::string worldFrame() const;

    /// LiDAR orientation at ts_ns or, if TF has not got there yet, at the latest instant available.
    std::optional<StampedRotation> lookupRotation(const std::string& world_frame, const std::string& lidar_frame, uint64_t ts_ns) const;

    /**
     * @brief Least-squares velocity of the LiDAR origin over 100 ms of poses that TF really has.
     *        The window is centred on ts_ns, or ends at the latest pose if that is not possible.
     */
    std::optional<StampedVelocity> estimateVelocity(const std::string& world_frame, const std::string& lidar_frame, uint64_t ts_ns) const;

    /**
     * @brief Pose of the IMU in the LiDAR frame.
     * @param[out] exact false if the IMU frame is not in TF and the left camera frame is used instead
     *             (same orientation, about 2 cm away on a ZED 2i).
     */
    std::optional<Eigen::Isometry3d> lookupImuExtrinsics(const std::string& lidar_frame, const std::string& imu_frame, bool& exact) const;

private:
    std::optional<Eigen::Isometry3d> lookup(const std::string& target, const std::string& source,
                                            const rclcpp::Time& time, uint64_t* stamp_ns = nullptr) const;
    void addStaticIfMissing(const std::string& parent, const std::string& child, const Eigen::Isometry3d& T);

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Clock::SharedPtr clock_;
    Eigen::Isometry3d T_camera_lidar_ = Eigen::Isometry3d::Identity();
    std::string camera_optical_frame_;
};

} // namespace lidar_perception
