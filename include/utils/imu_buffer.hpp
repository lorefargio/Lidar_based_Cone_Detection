#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <vector>

namespace lidar_perception {

/**
 * @struct ImuData
 * @brief One inertial sample, expressed in the IMU frame.
 */
struct ImuData {
    uint64_t ts_ns = 0;                                       ///< Sample time (ns).
    Eigen::Vector3d angular_vel = Eigen::Vector3d::Zero();    ///< Angular velocity (rad/s).
    Eigen::Vector3d linear_accel = Eigen::Vector3d::Zero();   ///< Specific force, i.e. +g upwards at rest (m/s^2).
};

/**
 * @class ImuBuffer
 * @brief Thread-safe, time-ordered history of IMU samples.
 */
class ImuBuffer {
public:
    /**
     * @brief Adds a sample. Non-finite samples are dropped, and a jump back in time
     *        (rosbag restart or loop) clears the history.
     */
    void add(const ImuData& data);

    /**
     * @brief Returns the samples in [start, end] plus the ones that bracket the window, so that
     *        the caller can interpolate at both ends.
     */
    std::vector<ImuData> getWindow(uint64_t start_ts_ns, uint64_t end_ts_ns) const;

    std::size_t size() const;

private:
    mutable std::mutex mutex_;
    std::deque<ImuData> history_;
};

} // namespace lidar_perception
