#pragma once

#include "utils/types.hpp"

namespace lidar_perception {

/// Removes non-finite points and those outside [min_range, max_range] on the horizontal plane.
void cropRange(PointCloud& cloud, float min_range, float max_range);

/**
 * @brief Removes repeated returns.
 *
 * In dual-return mode the sensor sends every firing twice; when the strongest return is also the
 * last one the two points are identical. Each point is compared with the previous one of the same ring.
 */
void removeDuplicateReturns(PointCloud& cloud);

} // namespace lidar_perception
