#include <gtest/gtest.h>

#include <cmath>
#include <functional>

#include "utils/deskewer.hpp"

using namespace lidar_perception;
using Eigen::Vector3d;

namespace {

constexpr uint64_t kT0 = 1776248551000000000ULL;
constexpr double kG = 9.80665;

uint64_t at(double s) { return kT0 + static_cast<int64_t>(std::llround(s * 1e9)); }

/// LiDAR axes: x right, y forward, z up. IMU axes: x forward, y left, z up.
Eigen::Matrix3d lidarFromImu() {
    Eigen::Matrix3d R;
    R << 0, -1, 0,
         1, 0, 0,
         0, 0, 1;
    return R;
}

/// Planar motion of the LiDAR origin in a z-up world.
struct Motion {
    std::function<Vector3d(double)> position, velocity, acceleration;
    double yaw_rate = 0.0;

    Eigen::Quaterniond q(double t) const { return Eigen::Quaterniond(Eigen::AngleAxisd(yaw_rate * t, Vector3d::UnitZ())); }

    std::vector<ImuData> imu(const Vector3d& t_lidar_imu, double from = -0.2, double to = 0.2) const {
        std::vector<ImuData> out;
        const Vector3d w(0, 0, yaw_rate);
        for (double t = from; t <= to + 1e-9; t += 0.005) {
            const Vector3d a_imu = acceleration(t) + q(t) * w.cross(w.cross(t_lidar_imu));
            const Vector3d f_lidar = q(t).conjugate() * (a_imu + Vector3d(0, 0, kG));
            ImuData s;
            s.ts_ns = at(t);
            s.angular_vel = lidarFromImu().transpose() * w;
            s.linear_accel = lidarFromImu().transpose() * f_lidar;
            out.push_back(s);
        }
        return out;
    }

    /// What the LiDAR measures at time t for a fixed world point.
    Vector3d measure(const Vector3d& world, double t) const { return q(t).conjugate() * (world - position(t)); }
};

Motion constantVelocity(const Vector3d& v) {
    return {[v](double t) { return Vector3d(v * t); }, [v](double) { return v; }, [](double) { return Vector3d(0, 0, 0); }, 0.0};
}

double maxResidual(const Motion& m, const Vector3d& lever, double prior_time, bool translate = true) {
    Deskewer::Config cfg;
    cfg.use_translation = translate;
    Deskewer d(cfg);
    d.setImuExtrinsics(lidarFromImu(), lever);
    EXPECT_TRUE(d.computeTrajectory(at(0), at(0), at(0.1), m.imu(lever),
        StampedRotation{at(prior_time), m.q(prior_time)}, StampedVelocity{at(prior_time), m.velocity(prior_time)}));
    double worst = 0.0;
    for (const Vector3d& world : {Vector3d(3, 10, -0.4), Vector3d(-5, 2, 0.1), Vector3d(0, -20, 0.3)}) {
        for (double t = 0.0; t <= 0.1; t += 0.01) {
            worst = std::max(worst, (d.transform(m.measure(world, t), at(t)) - m.measure(world, 0)).norm());
        }
    }
    return worst;
}

} // namespace

TEST(Deskewer, StationaryScanIsUnchanged) {
    // Regression: gravity on the wrong axis or with the wrong sign gave a fictitious 14 m/s^2 here.
    EXPECT_LT(maxResidual(constantVelocity(Vector3d::Zero()), Vector3d(0.06, 0.02, 0.05), 0.0), 1e-6);
}

TEST(Deskewer, ConstantVelocity) {
    EXPECT_LT(maxResidual(constantVelocity(Vector3d(0, 15, 0)), Vector3d::Zero(), 0.0), 1e-6);
}

TEST(Deskewer, PureYawRotatesAboutLidarZ) {
    // Regression: the yaw rate measured by the IMU used to be applied as roll.
    Motion m = constantVelocity(Vector3d::Zero());
    m.yaw_rate = 0.8;
    EXPECT_LT(maxResidual(m, Vector3d::Zero(), 0.0), 1e-3);

    Deskewer d;
    d.setImuExtrinsics(lidarFromImu(), Vector3d::Zero());
    ASSERT_TRUE(d.computeTrajectory(at(0), at(0), at(0.1), m.imu(Vector3d::Zero()), std::nullopt, std::nullopt));
    const Vector3d p = d.transform(Vector3d(0, 10, 0.5), at(0.1));
    EXPECT_NEAR(p.z(), 0.5, 1e-9);
    EXPECT_NEAR(p.x(), -10 * std::sin(0.08), 1e-6);
}

TEST(Deskewer, CorneringWithLeverArmAndOldPrior) {
    // Circular motion: 9 m/s on an 11 m radius, with velocity and orientation measured 80 ms before the scan.
    const double w = 9.0 / 11.0, r = 11.0;
    Motion m;
    m.yaw_rate = w;
    m.position = [=](double t) { return Vector3d(r * std::cos(w * t) - r, r * std::sin(w * t), 0); };
    m.velocity = [=](double t) { return Vector3d(-r * w * std::sin(w * t), r * w * std::cos(w * t), 0); };
    m.acceleration = [=](double t) { return Vector3d(-r * w * w * std::cos(w * t), -r * w * w * std::sin(w * t), 0); };
    EXPECT_LT(maxResidual(m, Vector3d(0.06, -0.3, 0.05), -0.08), 2e-3);
}

TEST(Deskewer, Braking) {
    Motion m;
    m.position = [](double t) { return Vector3d(0, 15 * t - 5 * t * t, 0); };
    m.velocity = [](double t) { return Vector3d(0, 15 - 10 * t, 0); };
    m.acceleration = [](double) { return Vector3d(0, -10, 0); };
    EXPECT_LT(maxResidual(m, Vector3d::Zero(), -0.05), 1e-6);
}

TEST(Deskewer, RotationOnlyLeavesTranslation) {
    EXPECT_NEAR(maxResidual(constantVelocity(Vector3d(0, 10, 0)), Vector3d::Zero(), 0.0, false), 1.0, 1e-6);
}

TEST(Deskewer, StaleInputsAreRejected) {
    const Motion m = constantVelocity(Vector3d(0, 10, 0));
    Deskewer d;
    d.setImuExtrinsics(lidarFromImu(), Vector3d::Zero());
    EXPECT_FALSE(d.computeTrajectory(at(1.0), at(1.0), at(1.1), m.imu(Vector3d::Zero()), std::nullopt, std::nullopt));
    EXPECT_FALSE(d.computeTrajectory(at(0), at(0), at(0.1), {}, std::nullopt, std::nullopt));
    const Vector3d p(1, 2, 3);
    EXPECT_EQ(d.transform(p, at(0.05)), p);
    ASSERT_TRUE(d.computeTrajectory(at(0), at(0), at(0.1), m.imu(Vector3d::Zero()),
        StampedRotation{at(-1.0), m.q(0)}, StampedVelocity{at(-1.0), m.velocity(0)}));
    EXPECT_FALSE(d.isTranslationCompensated());
}
