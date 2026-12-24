#include "utils/clock_aligner.hpp"

#include <algorithm>
#include <cstdlib>

namespace lidar_perception {

void ClockAligner::MinDelayFilter::update(int64_t stamp_ns, int64_t arrival_ns) {
    const int64_t diff = stamp_ns - arrival_ns;
    if (!samples_.empty() && std::llabs(diff - last_diff_ns_) > kJumpNs) samples_.clear();
    last_diff_ns_ = diff;
    last_arrival_ns_ = arrival_ns;

    while (!samples_.empty() && samples_.back().diff_ns <= diff) samples_.pop_back();
    samples_.push_back({arrival_ns, diff});
    while (samples_.front().arrival_ns < arrival_ns - kWindowNs) samples_.pop_front();
}

std::optional<int64_t> ClockAligner::MinDelayFilter::value() const {
    if (samples_.empty()) return std::nullopt;
    return samples_.front().diff_ns;
}

void ClockAligner::updateReference(uint64_t stamp_ns, uint64_t arrival_ns) {
    std::lock_guard<std::mutex> lock(mutex_);
    reference_.update(static_cast<int64_t>(stamp_ns), static_cast<int64_t>(arrival_ns));
}

void ClockAligner::updateLidar(uint64_t scan_start_ns, uint64_t arrival_ns) {
    std::lock_guard<std::mutex> lock(mutex_);
    const int64_t start = static_cast<int64_t>(scan_start_ns);

    // The driver publishes when the rotation is complete, i.e. one period after the header stamp.
    // Dropped scans make the difference larger, so follow the smallest recent value.
    const int64_t period = start - last_scan_start_ns_;
    if (last_scan_start_ns_ != 0 && period > 0 && period < kMaxPeriodNs) {
        scan_period_ns_ = (scan_period_ns_ == 0) ? period : std::min(period, scan_period_ns_ + scan_period_ns_ / 100);
    }
    last_scan_start_ns_ = start;

    lidar_.update(start + scan_period_ns_, static_cast<int64_t>(arrival_ns));
    refreshOffset();
}

void ClockAligner::refreshOffset() {
    const auto lidar = lidar_.value();
    const auto reference = reference_.value();
    if (!lidar || !reference) return;
    // Without recent reference messages the comparison is meaningless: keep the last offset.
    if (lidar_.lastArrival() - reference_.lastArrival() > kJumpNs) return;

    const int64_t offset = *lidar - *reference;
    offset_ns_ = (std::llabs(offset) < kSameDomainNs) ? 0 : offset;
    initialized_ = true;
}

bool ClockAligner::isInitialized() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initialized_;
}

int64_t ClockAligner::getOffset() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return offset_ns_;
}

uint64_t ClockAligner::alignTimestamp(uint64_t lidar_ts_ns) const {
    return static_cast<uint64_t>(static_cast<int64_t>(lidar_ts_ns) - getOffset());
}

} // namespace lidar_perception
