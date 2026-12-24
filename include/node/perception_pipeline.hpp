#pragma once

#include <memory>
#include <vector>
#include <string>
#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>

#include "utils/types.hpp"
#include "node/pipeline_config.hpp"
#include "filtering/ground_remover_interface.hpp"
#include "clustering/clusterer_interface.hpp"
#include "estimation/cone_estimator.hpp"
#include "utils/transform_manager.hpp"
#include "utils/deskewer.hpp"
#include "utils/imu_buffer.hpp"
#include "utils/performance_profiler.hpp"
#include "utils/cluster_logger.hpp"

namespace lidar_perception {

/**
 * @class PerceptionPipeline
 * @brief Facade class encapsulating all point cloud algorithm stages, independent of the ROS 2 node.
 */
class PerceptionPipeline {
public:
    /**
     * @brief Initialize all pipeline stages using factories and parameters.
     */
    void initialize(const PipelineConfig& config, const rclcpp::Clock::SharedPtr& clock);

    /**
     * @brief Runs the complete perception pipeline on a cloud already cleaned by preProcess().
     */
    std::vector<Cone> run(
        PointCloudPtr& input_cloud, 
        uint64_t target_ts_ns, 
        const std::string& frame_id, 
        int frame_counter, 
        const PipelineConfig& config, 
        ClusterLogger* cluster_logger, 
        PerformanceProfiler* profiler,
        PointCloudPtr& obstacles_out,
        PointCloudPtr& ground_out,
        std::vector<PointCloudPtr>& merged_clusters_out);

    /// Range crop, invalid point removal and dual-return de-duplication.
    static void preProcess(PointCloud& cloud, const PipelineConfig& config);

    /// Null when deskewing is disabled.
    ImuBuffer* getImuBuffer() { return imu_buffer_.get(); }

private:
    void updateImuExtrinsics(const std::string& frame_id, const PipelineConfig& config);

    void performDeskewing(
        uint64_t target_ts_ns, 
        const std::string& frame_id, 
        PointCloud& cloud, 
        const PipelineConfig& config, 
        PerformanceProfiler* profiler);
        
    void performClusteringAndMerging(
        const PointCloudPtr& obstacles_cloud, 
        std::vector<PointCloudPtr>& merged_clusters, 
        const PipelineConfig& config, 
        PerformanceProfiler* profiler);
        
    void aggregateDuplicates(
        const std::vector<Cone>& candidate_cones, 
        std::vector<Cone>& final_cones, 
        const PipelineConfig& config, 
        PerformanceProfiler* profiler);

    std::unique_ptr<GroundRemoverInterface> ground_remover_;
    std::unique_ptr<ClustererInterface> clusterer_;
    std::unique_ptr<ConeEstimator> estimator_;
    std::unique_ptr<TransformManager> tf_manager_;
    std::unique_ptr<ImuBuffer> imu_buffer_;
    Deskewer deskewer_;
    bool imu_extrinsics_ready_ = false;
    bool imu_extrinsics_exact_ = false;
};

} // namespace lidar_perception
