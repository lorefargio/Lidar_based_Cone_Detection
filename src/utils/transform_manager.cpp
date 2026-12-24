#include "utils/transform_manager.hpp"

#include <array>
#include <cmath>
#include <stdexcept>

#include <tf2_eigen/tf2_eigen.hpp>

namespace lidar_perception {

namespace {
const char* const kCameraLink = "zed_camera_link";
const char* const kCameraCenter = "zed_camera_center";
const char* const kLeftCamera = "zed_left_camera_frame";

/// REP 103 body axes (x forward, y left, z up) seen from the optical frame (z forward, x right, y down).
Eigen::Isometry3d opticalInBody() {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() << 0, 0, 1,
                 -1, 0, 0,
                  0, -1, 0;
    return T;
}

double deg2rad(double deg) { return deg * M_PI / 180.0; }
} // namespace

TransformManager::TransformManager(const rclcpp::Clock::SharedPtr& clock,
                                   const std::vector<double>& rot,
                                   const std::vector<double>& trans,
                                   double roll_deg, double pitch_deg, double yaw_deg,
                                   const std::string& camera_optical_frame)
    : clock_(clock), camera_optical_frame_(camera_optical_frame) {
    if (rot.size() != 9 || trans.size() != 3) {
        throw std::invalid_argument("extrinsic_rotation needs 9 values and extrinsic_translation needs 3");
    }
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(clock);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    Eigen::Matrix3d R;
    for (int i = 0; i < 9; ++i) R(i / 3, i % 3) = rot[i];
    R = R * (Eigen::AngleAxisd(deg2rad(yaw_deg), Eigen::Vector3d::UnitZ()) *
             Eigen::AngleAxisd(deg2rad(pitch_deg), Eigen::Vector3d::UnitY()) *
             Eigen::AngleAxisd(deg2rad(roll_deg), Eigen::Vector3d::UnitX())).toRotationMatrix();
    // Six-digit yaml values are not exactly orthonormal.
    T_camera_lidar_.linear() = Eigen::Quaterniond(R).normalized().toRotationMatrix();
    T_camera_lidar_.translation() = Eigen::Vector3d(trans[0], trans[1], trans[2]);
}

void TransformManager::addStaticIfMissing(const std::string& parent, const std::string& child, const Eigen::Isometry3d& T) {
    if (tf_buffer_->canTransform(parent, child, tf2::TimePointZero)) return;
    geometry_msgs::msg::TransformStamped msg = tf2::eigenToTransform(T);
    msg.header.stamp = clock_->now();
    msg.header.frame_id = parent;
    msg.child_frame_id = child;
    tf_buffer_->setTransform(msg, "lidar_perception_static", true);
}

void TransformManager::ensureStaticTransforms(const std::string& lidar_frame) {
    // Values of the ZED 2i URDF. A real /tf_static message received later replaces them.
    Eigen::Isometry3d center = Eigen::Isometry3d::Identity();
    center.translation().z() = 0.015;
    Eigen::Isometry3d left = Eigen::Isometry3d::Identity();
    left.translation() = Eigen::Vector3d(-0.01, 0.05995845, 0.0);

    addStaticIfMissing(kCameraLink, kCameraCenter, center);
    addStaticIfMissing(kCameraCenter, kLeftCamera, left);
    addStaticIfMissing(kLeftCamera, camera_optical_frame_, opticalInBody());
    addStaticIfMissing(camera_optical_frame_, lidar_frame, T_camera_lidar_);
}

std::string TransformManager::worldFrame() const {
    return tf_buffer_->_frameExists("odom") ? "odom" : "map";
}

std::optional<Eigen::Isometry3d> TransformManager::lookup(
    const std::string& target, const std::string& source, const rclcpp::Time& time, uint64_t* stamp_ns) const {
    try {
        const auto msg = tf_buffer_->lookupTransform(target, source, time);
        if (stamp_ns) *stamp_ns = static_cast<uint64_t>(rclcpp::Time(msg.header.stamp).nanoseconds());
        return tf2::transformToEigen(msg);
    } catch (const tf2::TransformException&) {
        return std::nullopt;
    }
}

std::optional<StampedRotation> TransformManager::lookupRotation(
    const std::string& world_frame, const std::string& lidar_frame, uint64_t ts_ns) const {
    uint64_t stamp = 0;
    auto T = lookup(world_frame, lidar_frame, rclcpp::Time(static_cast<int64_t>(ts_ns)), &stamp);
    if (!T) T = lookup(world_frame, lidar_frame, rclcpp::Time(0), &stamp);
    if (!T || stamp == 0) return std::nullopt;
    return StampedRotation{stamp, Eigen::Quaterniond(T->linear()).normalized()};
}

std::optional<StampedVelocity> TransformManager::estimateVelocity(
    const std::string& world_frame, const std::string& lidar_frame, uint64_t ts_ns) const {
    constexpr int kSamples = 6;
    constexpr int64_t kStepNs = 20000000LL;
    constexpr int64_t kSpanNs = (kSamples - 1) * kStepNs;

    uint64_t latest = 0;
    if (!lookup(world_frame, lidar_frame, rclcpp::Time(0), &latest) || latest == 0) return std::nullopt;
    const int64_t end = std::min(static_cast<int64_t>(ts_ns) + kSpanNs / 2, static_cast<int64_t>(latest));

    std::array<Eigen::Vector3d, kSamples> p;
    std::array<double, kSamples> u;
    double sum_u2 = 0.0;
    for (int i = 0; i < kSamples; ++i) {
        const auto T = lookup(world_frame, lidar_frame, rclcpp::Time(end - kSpanNs + i * kStepNs));
        if (!T) return std::nullopt;
        p[i] = T->translation();
        u[i] = (i * kStepNs - kSpanNs / 2.0) * 1e-9;  // zero mean
        sum_u2 += u[i] * u[i];
    }

    StampedVelocity out;
    out.ts_ns = static_cast<uint64_t>(end - kSpanNs / 2);
    for (int i = 0; i < kSamples; ++i) out.v_world += u[i] / sum_u2 * p[i];
    return out;
}

std::optional<Eigen::Isometry3d> TransformManager::lookupImuExtrinsics(
    const std::string& lidar_frame, const std::string& imu_frame, bool& exact) const {
    exact = true;
    if (auto T = lookup(lidar_frame, imu_frame, rclcpp::Time(0))) return T;
    exact = false;
    return lookup(lidar_frame, kLeftCamera, rclcpp::Time(0));
}

} // namespace lidar_perception
