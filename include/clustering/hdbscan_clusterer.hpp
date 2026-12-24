#pragma once

#include "clustering/clusterer_interface.hpp"
#include <pcl/search/kdtree.h>
#include <vector>

namespace lidar_perception {

/**
 * @class HDBSCANClusterer
 * @brief Single-linkage clustering on the HDBSCAN mutual-reachability distance, cut at a fixed level.
 *
 * This is not full HDBSCAN: there is no condensed tree and no stability-based cluster selection.
 * Distances are divided by (1 + alpha * range) to compensate the beam divergence, the spanning
 * forest is built on the k-nearest-neighbour graph, and edges longer than max_dist are cut.
 */
class HDBSCANClusterer : public ClustererInterface {
public:
    struct Config {
        int min_pts = 3;              ///< Neighbors for density calculation (matching DBSCAN).
        int min_cluster_size = 3;     ///< Min points for a valid cone.
        int max_cluster_size = 300;   ///< Max points for a valid cone.
        float alpha_scaling = 0.01f;  ///< Subtle beam divergence compensation.
        float max_dist = 0.30f;       ///< Longest link inside a cluster, at zero range (m).
    };

    HDBSCANClusterer();
    explicit HDBSCANClusterer(const Config& config);

    void cluster(const PointCloudPtr& cloud, std::vector<PointCloudPtr>& clusters) override;

private:
    Config config_;
    pcl::search::KdTree<PointT>::Ptr tree_;

    struct Edge {
        int u, v;
        float weight;
        bool operator<(const Edge& other) const { return weight < other.weight; }
    };

    void extract(const PointCloudPtr& cloud, const std::vector<int>& indices, std::vector<PointCloudPtr>& clusters);

    // Persistent buffers
    std::vector<float> core_distances_;
    std::vector<int> nn_indices_;
    std::vector<float> nn_dists_;
    std::vector<Edge> edges_;

    struct UnionFind {
        std::vector<int> parent;
        std::vector<int> size;
        UnionFind(int n) {
            parent.resize(n);
            size.assign(n, 1);
            for(int i=0; i<n; ++i) parent[i] = i;
        }
        int find(int i) {
            if (parent[i] == i) return i;
            return parent[i] = find(parent[i]);
        }
        void unite(int i, int j) {
            int root_i = find(i);
            int root_j = find(j);
            if (root_i == root_j) return;
            if (size[root_i] > size[root_j]) std::swap(root_i, root_j);
            parent[root_i] = root_j;
            size[root_j] += size[root_i];
        }
    };
};

} // namespace lidar_perception
