#include "utils/deskewer.hpp"

#include <algorithm>
#include <cmath>

namespace lidar_perception {

namespace {

double secondsBetween(uint64_t from_ns, uint64_t to_ns) {
    return static_cast<double>(static_cast<int64_t>(to_ns) - static_cast<int64_t>(from_ns)) * 1e-9;
}

/// Linear interpolation; the closest sample is held outside of the measured span.
ImuData sampleAt(const std::vector<ImuData>& imu, uint64_t ts_ns) {
    auto next = std::lower_bound(imu.begin(), imu.end(), ts_ns,
        [](const ImuData& s, uint64_t t) { return s.ts_ns < t; });
    ImuData out;
    if (next == imu.begin()) {
        out = imu.front();
    } else if (next == imu.end()) {
        out = imu.back();
    } else {
        const ImuData& a = *std::prev(next);
        const ImuData& b = *next;
        const double alpha = secondsBetween(a.ts_ns, ts_ns) / secondsBetween(a.ts_ns, b.ts_ns);
        out.angular_vel = (1.0 - alpha) * a.angular_vel + alpha * b.angular_vel;
        out.linear_accel = (1.0 - alpha) * a.linear_accel + alpha * b.linear_accel;
    }
    out.ts_ns = ts_ns;
    return out;
}

Eigen::Quaterniond expMap(const Eigen::Vector3d& rot_vec) {
    const double angle = rot_vec.norm();
    if (angle < 1e-12) return Eigen::Quaterniond::Identity();
    return Eigen::Quaterniond(Eigen::AngleAxisd(angle, rot_vec / angle));
}

} // namespace

void Deskewer::setImuExtrinsics(const Eigen::Matrix3d& R_lidar_imu, const Eigen::Vector3d& t_lidar_imu) {
    R_lidar_imu_ = R_lidar_imu;
    r_imu_lidar_ = -t_lidar_imu;
}

bool Deskewer::computeTrajectory(uint64_t target_ts_ns, uint64_t begin_ts_ns, uint64_t end_ts_ns,
                                 const std::vector<ImuData>& imu,
                                 const std::optional<StampedRotation>& rotation,
                                 const std::optional<StampedVelocity>& velocity) {
    trajectory_.clear();
    translation_active_ = false;
    if (imu.empty()) return false;

    double closest_s = std::abs(secondsBetween(target_ts_ns, imu.front().ts_ns));
    for (const auto& s : imu) closest_s = std::min(closest_s, std::abs(secondsBetween(target_ts_ns, s.ts_ns)));
    if (closest_s > config_.max_imu_gap_s) return false;

    auto usable = [&](uint64_t ts) { return std::abs(secondsBetween(target_ts_ns, ts)) <= config_.max_prior_age_s; };
    const bool translate = config_.use_translation && rotation && velocity &&
                           usable(rotation->ts_ns) && usable(velocity->ts_ns);

    // Integration nodes: the IMU samples plus every instant where the state is needed exactly.
    std::vector<uint64_t> times = {target_ts_ns, std::min(begin_ts_ns, target_ts_ns), std::max(end_ts_ns, target_ts_ns)};
    if (translate) {
        times.push_back(rotation->ts_ns);
        times.push_back(velocity->ts_ns);
    }
    const auto [t_min, t_max] = std::minmax_element(times.begin(), times.end());
    const uint64_t first = *t_min, last = *t_max;
    for (const auto& s : imu) {
        if (s.ts_ns > first && s.ts_ns < last) times.push_back(s.ts_ns);
    }
    std::sort(times.begin(), times.end());
    times.erase(std::unique(times.begin(), times.end()), times.end());

    const std::size_t n = times.size();
    std::vector<ImuData> nodes(n);
    for (std::size_t i = 0; i < n; ++i) {
        nodes[i] = sampleAt(imu, times[i]);
        nodes[i].angular_vel = R_lidar_imu_ * nodes[i].angular_vel;
        // Specific force moved from the IMU to the LiDAR origin (the angular acceleration is neglected).
        const Eigen::Vector3d& w = nodes[i].angular_vel;
        nodes[i].linear_accel = R_lidar_imu_ * nodes[i].linear_accel + w.cross(w.cross(r_imu_lidar_));
    }

    const std::size_t m = std::lower_bound(times.begin(), times.end(), target_ts_ns) - times.begin();
    trajectory_.resize(n);
    trajectory_[m] = {target_ts_ns, Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};

    // 1. Orientation relative to t0, forwards and backwards (dt is negative backwards).
    auto propagateRotation = [&](std::size_t from, std::size_t to) {
        const double dt = secondsBetween(times[from], times[to]);
        const Eigen::Vector3d w = 0.5 * (nodes[from].angular_vel + nodes[to].angular_vel);
        trajectory_[to] = {times[to], (trajectory_[from].q * expMap(w * dt)).normalized(),
                           Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
    };
    for (std::size_t k = m; k + 1 < n; ++k) propagateRotation(k, k + 1);
    for (std::size_t k = m; k > 0; --k) propagateRotation(k, k - 1);

    if (!translate) return true;

    // 2. Translation, first with zero velocity at t0. Gravity is expressed in the LiDAR frame at t0.
    const Eigen::Quaterniond q_world_target =
        (rotation->q_world_lidar * interpolate(rotation->ts_ns).q.conjugate()).normalized();
    const Eigen::Vector3d g_target = q_world_target.conjugate() * config_.gravity_world;

    auto propagateTranslation = [&](std::size_t from, std::size_t to) {
        const double dt = secondsBetween(times[from], times[to]);
        const Eigen::Vector3d a = 0.5 * (trajectory_[from].q * nodes[from].linear_accel +
                                         trajectory_[to].q * nodes[to].linear_accel) + g_target;
        trajectory_[to].p = trajectory_[from].p + trajectory_[from].v * dt + 0.5 * a * dt * dt;
        trajectory_[to].v = trajectory_[from].v + a * dt;
    };
    for (std::size_t k = m; k + 1 < n; ++k) propagateTranslation(k, k + 1);
    for (std::size_t k = m; k > 0; --k) propagateTranslation(k, k - 1);

    // 3. The problem is linear in the initial velocity: pick it so that the trajectory matches the
    //    measured velocity at the time it was measured.
    const Eigen::Vector3d v0 = q_world_target.conjugate() * velocity->v_world - interpolate(velocity->ts_ns).v;
    for (auto& pose : trajectory_) {
        pose.p += v0 * secondsBetween(target_ts_ns, pose.ts_ns);
        pose.v += v0;
    }
    translation_active_ = true;
    return true;
}

Deskewer::Pose Deskewer::interpolate(uint64_t ts_ns) const {
    auto next = std::lower_bound(trajectory_.begin(), trajectory_.end(), ts_ns,
        [](const Pose& s, uint64_t t) { return s.ts_ns < t; });
    if (next == trajectory_.begin()) return trajectory_.front();
    if (next == trajectory_.end()) return trajectory_.back();

    const Pose& a = *std::prev(next);
    const Pose& b = *next;
    const double alpha = secondsBetween(a.ts_ns, ts_ns) / secondsBetween(a.ts_ns, b.ts_ns);
    Pose out;
    out.ts_ns = ts_ns;
    // Nodes are a few milliseconds apart: normalised lerp is as accurate as slerp and cheaper.
    out.q.coeffs() = (1.0 - alpha) * a.q.coeffs() + alpha * b.q.coeffs();
    out.q.normalize();
    out.p = (1.0 - alpha) * a.p + alpha * b.p;
    out.v = (1.0 - alpha) * a.v + alpha * b.v;
    return out;
}

Eigen::Vector3d Deskewer::transform(const Eigen::Vector3d& point, uint64_t ts_ns) const {
    if (trajectory_.empty()) return point;
    const Pose pose = interpolate(ts_ns);
    return pose.q * point + pose.p;
}

} // namespace lidar_perception
