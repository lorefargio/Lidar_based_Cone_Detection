#include <gtest/gtest.h>

#include "utils/clock_aligner.hpp"
#include "utils/imu_buffer.hpp"

using namespace lidar_perception;

namespace {
constexpr int64_t kMs = 1000000;
constexpr int64_t kSec = 1000 * kMs;
constexpr int64_t kCam = 1776248551LL * kSec;

/// Runs both streams: IMU at 100 Hz, LiDAR at 10 Hz published one period + 5 ms after the header stamp.
void run(ClockAligner& a, int64_t from_ms, int64_t to_ms, int64_t lidar_minus_cam_ns, bool imu = true) {
    for (int64_t t = from_ms; t < to_ms; t += 10) {
        const int64_t jitter = (t * 7919 % 13) * kMs;
        if (imu) a.updateReference(kCam + t * kMs, t * kMs + 2 * kMs + jitter);
        if (t % 100 == 0) a.updateLidar(kCam + (t - 100) * kMs + lidar_minus_cam_ns, t * kMs + 5 * kMs + jitter);
    }
}
} // namespace

TEST(ClockAligner, WithoutReferenceNothingIsChanged) {
    // Regression: the PC wall clock used to be locked in when a scan came before the first IMU message.
    ClockAligner a;
    run(a, 1000, 2000, -9 * 365 * 86400 * kSec, false);
    EXPECT_FALSE(a.isInitialized());
    EXPECT_EQ(a.alignTimestamp(123), 123u);
}

TEST(ClockAligner, SynchronisedClocksAreLeftAlone) {
    ClockAligner a;
    run(a, 1000, 4000, 30 * kMs);
    EXPECT_TRUE(a.isInitialized());
    EXPECT_EQ(a.getOffset(), 0);
}

TEST(ClockAligner, OffsetDoesNotIncludeTheScanDuration) {
    // Regression: the offset used to be about 100 ms short, i.e. one rotation.
    const int64_t offset = -9LL * 365 * 86400 * kSec;
    ClockAligner a;
    run(a, 1000, 4000, offset);
    EXPECT_NEAR(static_cast<double>(a.getOffset() - offset), 0.0, 6.0 * kMs);
}

TEST(ClockAligner, RecoversFromAClockJump) {
    ClockAligner a;
    run(a, 1000, 3000, -9LL * 365 * 86400 * kSec);
    run(a, 3000, 3500, 0);
    EXPECT_EQ(a.getOffset(), 0);
}

TEST(ImuBuffer, WindowIncludesBracketsAndSurvivesRestart) {
    ImuBuffer b;
    for (int i = 0; i < 10; ++i) { ImuData d; d.ts_ns = 5000000000ULL + i * 10000000ULL; b.add(d); }
    const auto w = b.getWindow(5025000000ULL, 5045000000ULL);
    ASSERT_EQ(w.size(), 4u);
    EXPECT_EQ(w.front().ts_ns, 5020000000ULL);
    EXPECT_EQ(w.back().ts_ns, 5050000000ULL);

    ImuData nan; nan.ts_ns = 5200000000ULL; nan.angular_vel.x() = std::nan("");
    b.add(nan);
    EXPECT_EQ(b.size(), 10u);
    ImuData again; again.ts_ns = 1000000000ULL;
    b.add(again);
    EXPECT_EQ(b.size(), 1u);
}
