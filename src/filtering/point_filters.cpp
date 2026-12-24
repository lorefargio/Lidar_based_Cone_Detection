#include "filtering/point_filters.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace lidar_perception {

namespace {
void finalize(PointCloud& cloud) {
    cloud.width = static_cast<uint32_t>(cloud.points.size());
    cloud.height = 1;
    cloud.is_dense = true;
}
} // namespace

void cropRange(PointCloud& cloud, float min_range, float max_range) {
    const float min_r2 = min_range * min_range;
    const float max_r2 = max_range * max_range;
    auto it = std::remove_if(cloud.points.begin(), cloud.points.end(), [&](const PointT& pt) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) return true;
        const float r2 = pt.x * pt.x + pt.y * pt.y;
        return r2 > max_r2 || r2 < min_r2;
    });
    cloud.points.erase(it, cloud.points.end());
    finalize(cloud);
}

void removeDuplicateReturns(PointCloud& cloud) {
    struct Xyz { float x, y, z; };
    constexpr float kNone = std::numeric_limits<float>::max();
    std::vector<Xyz> last(256, {kNone, kNone, kNone});

    auto it = std::remove_if(cloud.points.begin(), cloud.points.end(), [&](const PointT& pt) {
        if (pt.ring >= last.size()) last.resize(pt.ring + 1u, {kNone, kNone, kNone});
        Xyz& prev = last[pt.ring];
        if (prev.x == pt.x && prev.y == pt.y && prev.z == pt.z) return true;
        prev = {pt.x, pt.y, pt.z};
        return false;
    });
    cloud.points.erase(it, cloud.points.end());
    finalize(cloud);
}

} // namespace lidar_perception
