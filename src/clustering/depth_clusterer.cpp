#include "clustering/depth_clusterer.hpp"
#include <cmath>
#include <queue>
#include <algorithm>

namespace lidar_perception {

namespace {
constexpr int kRingWindow = 2;
constexpr int kColWindow = 5;
}

DepthClusterer::DepthClusterer() : DepthClusterer(Config()) {}

DepthClusterer::DepthClusterer(const Config& config) : config_(config) {
    theta_threshold_rad_ = config_.theta_threshold_deg * M_PI / 180.0f;
}

void DepthClusterer::cluster(const PointCloudPtr& cloud, std::vector<PointCloudPtr>& clusters) {
    if (cloud->empty()) return;

    // Phase 1: Robust Range Image Mapping
    int num_rings = 0;
    for (const auto& pt : cloud->points) num_rings = std::max(num_rings, pt.ring + 1);
    const int num_cols = config_.num_cols;
    std::vector<int> range_image(num_rings * num_cols, -1);
    std::vector<float> ranges(cloud->size());
    
    for (size_t i = 0; i < cloud->size(); ++i) {
        const auto& pt = cloud->points[i];
        int row = pt.ring;
        float azimuth = std::atan2(pt.y, pt.x);
        int col = static_cast<int>((azimuth + M_PI) / (2.0 * M_PI) * num_cols) % num_cols;

        // In case of voxelization collisions, keep the point closest to the sensor
        int idx = row * num_cols + col;
        float r = std::sqrt(pt.x*pt.x + pt.y*pt.y + pt.z*pt.z);
        if (range_image[idx] == -1 || r < ranges[range_image[idx]]) {
            range_image[idx] = static_cast<int>(i);
            ranges[i] = r;
        }
    }

    // Phase 2: BFS with Neighborhood Window (Voxel-Proof)
    std::vector<int> labels(cloud->size(), -1);
    
    for (int r = 0; r < num_rings; ++r) {
        for (int c = 0; c < num_cols; ++c) {
            int pt_idx = range_image[r * num_cols + c];
            if (pt_idx == -1 || labels[pt_idx] != -1) continue;

            PointCloudPtr current_cluster(new PointCloud);
            std::queue<std::pair<int, int>> q;
            q.push({r, c});
            labels[pt_idx] = 1;

            while (!q.empty()) {
                auto [curr_r, curr_c] = q.front();
                q.pop();

                int curr_idx = range_image[curr_r * num_cols + curr_c];
                current_cluster->push_back(cloud->points[curr_idx]);

                // At 20 Hz consecutive firings are 0.4 deg apart, i.e. more than two of the 2048 columns:
                // the window must be wide enough to reach the next firing even if one is missing.
                for (int dr = -kRingWindow; dr <= kRingWindow; ++dr) {
                    for (int dc = -kColWindow; dc <= kColWindow; ++dc) {
                        if (dr == 0 && dc == 0) continue;

                        int next_r = curr_r + dr;
                        int next_c = (curr_c + dc + num_cols) % num_cols;

                        if (next_r < 0 || next_r >= num_rings) continue;

                        int next_idx = range_image[next_r * num_cols + next_c];
                        if (next_idx == -1 || labels[next_idx] != -1) continue;

                        // Angle-Beta calculation
                        float d1 = ranges[curr_idx];
                        float d2 = ranges[next_idx];

                        // Angle between the two beams, taken from the points: valid for any ring layout
                        const auto& a = cloud->points[curr_idx];
                        const auto& b = cloud->points[next_idx];
                        const float cos_alpha = std::clamp((a.x * b.x + a.y * b.y + a.z * b.z) / (d1 * d2), -1.0f, 1.0f);
                        const float alpha = std::acos(cos_alpha);

                        float d_min = std::min(d1, d2);
                        float d_max = std::max(d1, d2);
                        float beta = std::atan2(d_min * std::sin(alpha), d_max - d_min * std::cos(alpha));

                        // Accept if geometric continuity is maintained
                        if (beta > theta_threshold_rad_) {
                            labels[next_idx] = 1;
                            q.push({next_r, next_c});
                        }
                    }
                }
            }

            if (current_cluster->size() >= static_cast<size_t>(config_.min_cluster_size) &&
                current_cluster->size() <= static_cast<size_t>(config_.max_cluster_size)) {
                clusters.push_back(current_cluster);
            }
        }
    }
}

} // namespace lidar_perception
