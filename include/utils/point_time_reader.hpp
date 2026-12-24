#pragma once

#include <cstdint>
#include <cstring>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace lidar_perception {

/**
 * @class PointTimeReader
 * @brief Reads the per-point time of a PointCloud2 as absolute seconds in the aligned clock.
 *
 * Handles the usual driver conventions: absolute seconds, microseconds or nanoseconds (float64),
 * seconds since the header stamp (float32/float64) and nanoseconds since the header stamp (uint32).
 * Clouds without a time field get the header stamp.
 */
class PointTimeReader {
public:
    /**
     * @param header_s Header stamp, already aligned.
     * @param clock_offset_s Offset subtracted from absolute point times.
     */
    PointTimeReader(const sensor_msgs::msg::PointCloud2& msg, double header_s, double clock_offset_s)
        : data_(msg.data.data()), step_(msg.point_step), header_s_(header_s), clock_offset_s_(clock_offset_s) {
        for (const auto& f : msg.fields) {
            if (f.name == "timestamp" || f.name == "time" || f.name == "t") {
                offset_ = f.offset;
                type_ = f.datatype;
                break;
            }
        }
    }

    double operator()(std::size_t i) const {
        using sensor_msgs::msg::PointField;
        const uint8_t* src = data_ + i * step_ + offset_;
        switch (type_) {
            case PointField::FLOAT64: return resolve(load<double>(src));
            case PointField::FLOAT32: return resolve(static_cast<double>(load<float>(src)));
            case PointField::UINT32: return header_s_ + load<uint32_t>(src) * 1e-9;
            default: return header_s_;
        }
    }

private:
    /// The fields are packed, so they are generally not aligned.
    template <typename T>
    static T load(const uint8_t* src) {
        T value;
        std::memcpy(&value, src, sizeof(T));
        return value;
    }

    double resolve(double t) const {
        if (t < 1e6) return header_s_ + t;           // relative seconds
        if (t > 1e17) t *= 1e-9;                     // nanoseconds
        else if (t > 1e14) t *= 1e-6;                // microseconds
        return t - clock_offset_s_;
    }

    const uint8_t* data_;
    std::size_t step_;
    double header_s_;
    double clock_offset_s_;
    uint32_t offset_ = 0;
    uint8_t type_ = 0;
};

} // namespace lidar_perception
