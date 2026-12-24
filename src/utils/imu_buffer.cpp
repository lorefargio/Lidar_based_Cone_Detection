#include "utils/imu_buffer.hpp"

#include <algorithm>

namespace lidar_perception {

namespace {
constexpr std::size_t kMaxSamples = 2000;
constexpr uint64_t kRestartGapNs = 1000000000ULL;
constexpr double kMaxAngularVel = 15.0;   // rad/s
constexpr double kMaxLinearAccel = 80.0;  // m/s^2
} // namespace

void ImuBuffer::add(const ImuData& data) {
    if (!data.angular_vel.allFinite() || !data.linear_accel.allFinite()) return;

    ImuData sample = data;
    sample.angular_vel = data.angular_vel.cwiseMax(-kMaxAngularVel).cwiseMin(kMaxAngularVel);
    sample.linear_accel = data.linear_accel.cwiseMax(-kMaxLinearAccel).cwiseMin(kMaxLinearAccel);

    std::lock_guard<std::mutex> lock(mutex_);
    if (!history_.empty() && sample.ts_ns + kRestartGapNs < history_.back().ts_ns) {
        history_.clear();
    }

    auto it = std::upper_bound(history_.begin(), history_.end(), sample.ts_ns,
        [](uint64_t t, const ImuData& s) { return t < s.ts_ns; });
    if (it != history_.begin() && std::prev(it)->ts_ns == sample.ts_ns) return;
    history_.insert(it, sample);

    while (history_.size() > kMaxSamples) history_.pop_front();
}

std::vector<ImuData> ImuBuffer::getWindow(uint64_t start_ts_ns, uint64_t end_ts_ns) const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto first = std::lower_bound(history_.begin(), history_.end(), start_ts_ns,
        [](const ImuData& s, uint64_t t) { return s.ts_ns < t; });
    auto last = std::upper_bound(first, history_.end(), end_ts_ns,
        [](uint64_t t, const ImuData& s) { return t < s.ts_ns; });

    if (first != history_.begin()) --first;
    if (last != history_.end()) ++last;
    return {first, last};
}

std::size_t ImuBuffer::size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return history_.size();
}

} // namespace lidar_perception
