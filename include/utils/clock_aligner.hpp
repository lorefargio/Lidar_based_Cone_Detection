#pragma once

#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>

namespace lidar_perception {

/**
 * @class ClockAligner
 * @brief Maps LiDAR timestamps into the clock domain of the camera/IMU (the one used by TF).
 *
 * Both streams are compared with the local monotonic clock. A message can only be late, never early,
 * so the largest (stamp - arrival) seen in a short window belongs to the least delayed message. The
 * clock offset is the difference between the two maxima. The PC wall clock is never used, so the
 * result is the same live and when replaying a rosbag.
 *
 * If the two clocks agree within kSameDomainNs they are considered synchronised (e.g. by PTP) and
 * the timestamps are left untouched.
 */
class ClockAligner {
public:
    /// Registers a camera/IMU message: header stamp and arrival time on the monotonic clock.
    void updateReference(uint64_t stamp_ns, uint64_t arrival_ns);

    /// Registers a LiDAR scan: header stamp (start of the sweep) and arrival time on the monotonic clock.
    void updateLidar(uint64_t scan_start_ns, uint64_t arrival_ns);

    /// True once both streams have been seen.
    bool isInitialized() const;

    /// LiDAR clock minus reference clock (0 if synchronised or not initialised yet).
    int64_t getOffset() const;

    uint64_t alignTimestamp(uint64_t lidar_ts_ns) const;

private:
    static constexpr int64_t kSameDomainNs = 1000000000LL;
    static constexpr int64_t kJumpNs = 500000000LL;
    static constexpr int64_t kWindowNs = 5000000000LL;
    static constexpr int64_t kMaxPeriodNs = 200000000LL;

    /// Largest (stamp - arrival) over the last kWindowNs. Restarts when the clock jumps.
    class MinDelayFilter {
    public:
        void update(int64_t stamp_ns, int64_t arrival_ns);
        std::optional<int64_t> value() const;
        int64_t lastArrival() const { return last_arrival_ns_; }
    private:
        struct Sample { int64_t arrival_ns, diff_ns; };
        std::deque<Sample> samples_;  ///< Monotonic queue, largest first.
        int64_t last_diff_ns_ = 0;
        int64_t last_arrival_ns_ = 0;
    };

    void refreshOffset();

    mutable std::mutex mutex_;
    MinDelayFilter reference_;
    MinDelayFilter lidar_;
    int64_t last_scan_start_ns_ = 0;
    int64_t scan_period_ns_ = 0;
    int64_t offset_ns_ = 0;
    bool initialized_ = false;
};

} // namespace lidar_perception
