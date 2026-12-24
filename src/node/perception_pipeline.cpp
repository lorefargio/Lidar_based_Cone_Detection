#include "node/perception_pipeline.hpp"
#include "filtering/ground_remover_factory.hpp"
#include "clustering/clusterer_factory.hpp"
#include "filtering/point_filters.hpp"

#include <pcl/common/centroid.h>
#include <pcl/common/impl/centroid.hpp>
#include <algorithm>
#include <stdexcept>

namespace lidar_perception {

void PerceptionPipeline::initialize(const PipelineConfig& config, const rclcpp::Clock::SharedPtr& clock) {
    // 1. Instantiate Ground Remover & Clusterer using Factories
    ground_remover_ = GroundRemoverFactory::create(config);
    clusterer_ = ClustererFactory::create(config);

    // 2. Instantiate Cone Estimator
    ConeEstimator::Config est_cfg;
    est_cfg.min_height = static_cast<float>(config.rule_min_height);
    est_cfg.max_height = static_cast<float>(config.rule_max_height);
    est_cfg.base_min_width = static_cast<float>(config.rule_base_min_width);
    est_cfg.max_width = static_cast<float>(config.rule_max_width);
    est_cfg.dynamic_width_decay = static_cast<float>(config.rule_dynamic_width_decay);
    est_cfg.min_points_at_10m = config.rule_min_points_at_10m;
    est_cfg.min_points_cap = config.rule_min_points_cap;
    est_cfg.min_intensity = static_cast<float>(config.rule_min_intensity);
    est_cfg.max_linearity = static_cast<float>(config.pca_max_linearity);
    est_cfg.max_linearity_large = static_cast<float>(config.pca_max_linearity_large);
    est_cfg.max_planarity = static_cast<float>(config.pca_max_planarity);
    est_cfg.min_scatter = static_cast<float>(config.pca_min_scatter);
    est_cfg.min_verticality = static_cast<float>(config.pca_min_verticality);
    est_cfg.ground_z_level = static_cast<float>(config.sensor_z);

    estimator_ = std::make_unique<ConeEstimator>(est_cfg);

    // 3. Deskewing support components
    if (config.use_deskewing) {
        tf_manager_ = std::make_unique<TransformManager>(
            clock, config.extrinsic_rotation, config.extrinsic_translation,
            config.roll_deg, config.pitch_deg, config.yaw_deg, config.camera_optical_frame);
        imu_buffer_ = std::make_unique<ImuBuffer>();

        Deskewer::Config deskew_cfg;
        deskew_cfg.use_translation = config.deskew_use_translation;
        if (config.world_up_axis == "z") {
            deskew_cfg.gravity_world = Eigen::Vector3d(0.0, 0.0, -9.80665);
        } else if (config.world_up_axis == "y") {
            deskew_cfg.gravity_world = Eigen::Vector3d(0.0, -9.80665, 0.0);
        } else {
            throw std::invalid_argument("world_up_axis must be 'z' or 'y', got '" + config.world_up_axis + "'");
        }
        deskewer_ = Deskewer(deskew_cfg);
    }
}

std::vector<Cone> PerceptionPipeline::run(
    PointCloudPtr& input_cloud, 
    uint64_t target_ts_ns, 
    const std::string& frame_id, 
    int frame_counter, 
    const PipelineConfig& config, 
    ClusterLogger* cluster_logger, 
    PerformanceProfiler* profiler,
    PointCloudPtr& obstacles_out,
    PointCloudPtr& ground_out,
    std::vector<PointCloudPtr>& merged_clusters_out) {

    std::vector<Cone> final_cones;
    if (input_cloud->empty()) return final_cones;

    // 1. Motion Compensation (Deskewing)
    performDeskewing(target_ts_ns, frame_id, *input_cloud, config, profiler);

    // 2. Ground Removal
    if (!ground_remover_) return final_cones;
    if (profiler) profiler->startTimer("ground_removal");
    ground_remover_->removeGround(input_cloud, obstacles_out, ground_out);
    if (profiler) profiler->stopTimer("ground_removal");

    // 3. Clustering & Merging
    performClusteringAndMerging(obstacles_out, merged_clusters_out, config, profiler);

    // 4. Cone geometric classification
    std::vector<Cone> candidate_cones;
    if (profiler) profiler->startTimer("estimation");
    for (size_t i = 0; i < merged_clusters_out.size(); ++i) {
        auto cone = estimator_->estimate(merged_clusters_out[i]);
        
        if (cluster_logger) {
            cone.features.frame_id = frame_counter;
            cone.features.cluster_id = static_cast<int>(i);
            cluster_logger->addCluster(cone.features);
        }

        if (cone.confidence > 0.5f) {
            candidate_cones.push_back(cone);
        } else {
            for (auto& half : estimator_->split(cone, merged_clusters_out[i])) {
                half.split_id = static_cast<int>(i) + 1;
                half.features.frame_id = frame_counter;
                half.features.cluster_id = static_cast<int>(i);
                if (cluster_logger) cluster_logger->addCluster(half.features);
                candidate_cones.push_back(half);
            }
        }
    }
    if (profiler) profiler->stopTimer("estimation");

    // 5. Duplicate Suppression
    aggregateDuplicates(candidate_cones, final_cones, config, profiler);

    return final_cones;
}

void PerceptionPipeline::preProcess(PointCloud& cloud, const PipelineConfig& config) {
    constexpr float kBlindSpot = 0.25f;
    cropRange(cloud, kBlindSpot, static_cast<float>(config.max_range));
    if (config.remove_duplicate_returns) removeDuplicateReturns(cloud);
}

void PerceptionPipeline::updateImuExtrinsics(const std::string& frame_id, const PipelineConfig& config) {
    if (imu_extrinsics_exact_) return;
    bool exact = false;
    const auto T_lidar_imu = tf_manager_->lookupImuExtrinsics(frame_id, config.imu_frame, exact);
    if (!T_lidar_imu) return;
    if (!exact && !imu_extrinsics_ready_) {
        RCLCPP_WARN(rclcpp::get_logger("lidar_perception"),
            "Frame '%s' is not in TF: using the left camera frame as IMU pose.", config.imu_frame.c_str());
    }
    deskewer_.setImuExtrinsics(T_lidar_imu->linear(), T_lidar_imu->translation());
    imu_extrinsics_ready_ = true;
    imu_extrinsics_exact_ = exact;
}

void PerceptionPipeline::performDeskewing(
    uint64_t target_ts_ns,
    const std::string& frame_id,
    PointCloud& cloud,
    const PipelineConfig& config,
    PerformanceProfiler* profiler) {

    if (!config.use_deskewing || !tf_manager_ || !imu_buffer_ || cloud.empty()) return;
    if (profiler) profiler->startTimer("deskewing");

    tf_manager_->ensureStaticTransforms(frame_id);
    updateImuExtrinsics(frame_id, config);

    double t_begin = cloud.points.front().timestamp;
    double t_end = t_begin;
    for (const auto& p : cloud.points) {
        t_begin = std::min(t_begin, p.timestamp);
        t_end = std::max(t_end, p.timestamp);
    }
    const uint64_t begin_ns = static_cast<uint64_t>(t_begin * 1e9);
    const uint64_t end_ns = static_cast<uint64_t>(t_end * 1e9);

    const std::string world = tf_manager_->worldFrame();
    const auto rotation = tf_manager_->lookupRotation(world, frame_id, target_ts_ns);
    const auto velocity = tf_manager_->estimateVelocity(world, frame_id, target_ts_ns);

    // The priors can be slightly older than the scan: fetch enough IMU history to bridge the gap.
    constexpr uint64_t kHistoryNs = 250000000ULL;
    const auto imu = imu_buffer_->getWindow(std::min(begin_ns, target_ts_ns) - kHistoryNs, std::max(end_ns, target_ts_ns) + kHistoryNs);

    // A sweep longer than this means that the point times are not usable.
    constexpr double kMaxSweepS = 0.25;
    const bool ok = imu_extrinsics_ready_ && (t_end - t_begin) < kMaxSweepS &&
                    deskewer_.computeTrajectory(target_ts_ns, begin_ns, end_ns, imu, rotation, velocity);
    if (!ok || (config.deskew_use_translation && !deskewer_.isTranslationCompensated())) {
        static rclcpp::Clock steady(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("lidar_perception"), steady, 2000, "Deskewing %s: %s",
            ok ? "limited to rotation" : "skipped",
            !imu_extrinsics_ready_ ? "IMU mounting unknown" : imu.empty() ? "no IMU data" :
            ok ? "no recent vehicle pose in TF" : "IMU data does not cover the scan");
    }

    if (ok) {
        const int n = static_cast<int>(cloud.points.size());
        double sum = 0.0, max = 0.0;
        #pragma omp parallel for schedule(static) reduction(+:sum) reduction(max:max)
        for (int i = 0; i < n; ++i) {
            auto& p = cloud.points[i];
            const Eigen::Vector3d before(p.x, p.y, p.z);
            const Eigen::Vector3d after = deskewer_.transform(before, static_cast<uint64_t>(p.timestamp * 1e9));
            const double shift = (after - before).norm();
            sum += shift;
            max = std::max(max, shift);
            p.x = static_cast<float>(after.x());
            p.y = static_cast<float>(after.y());
            p.z = static_cast<float>(after.z());
        }
        if (profiler) profiler->setDeskewMetrics(sum / n, max);
    }
    if (profiler) profiler->stopTimer("deskewing");
}

void PerceptionPipeline::performClusteringAndMerging(
    const PointCloudPtr& obstacles_cloud, 
    std::vector<PointCloudPtr>& merged_clusters, 
    const PipelineConfig& config, 
    PerformanceProfiler* profiler) {

    if (!clusterer_) return;

    if (profiler) profiler->startTimer("clustering");
    std::vector<PointCloudPtr> clusters;
    clusterer_->cluster(obstacles_cloud, clusters);
    if (profiler) profiler->stopTimer("clustering");

    if (profiler) profiler->startTimer("merging");
    std::vector<PointCloudPtr> valid_candidates;
    valid_candidates.reserve(clusters.size());
    int min_cluster = config.min_cluster_size;
    for (auto& c : clusters) {
        if (c->size() >= static_cast<size_t>(min_cluster)) valid_candidates.push_back(c);
    }

    std::vector<bool> merged_flag(valid_candidates.size(), false);
    std::vector<Eigen::Vector3f> centroids(valid_candidates.size());
    
    for(size_t i = 0; i < valid_candidates.size(); ++i) {
        Eigen::Vector4f c4;
        pcl::compute3DCentroid(*valid_candidates[i], c4);
        centroids[i] = c4.head<3>();
    }

    const float merge_dist = static_cast<float>(config.merge_dist);
    const float MERGE_DIST_SQ = merge_dist * merge_dist; 
    for (size_t i = 0; i < valid_candidates.size(); ++i) {
        if (merged_flag[i]) continue;
        
        PointCloudPtr current_cloud = valid_candidates[i];
        bool has_merged = false;

        for (size_t j = i + 1; j < valid_candidates.size(); ++j) {
            if (merged_flag[j]) continue;
            float dx = centroids[i][0] - centroids[j][0];
            float dy = centroids[i][1] - centroids[j][1];

            if (dx*dx + dy*dy < MERGE_DIST_SQ) {
                if (!has_merged) {
                    current_cloud.reset(new PointCloud(*valid_candidates[i]));
                    has_merged = true;
                }
                *current_cloud += *valid_candidates[j];
                merged_flag[j] = true; 
            }
        }
        merged_clusters.push_back(current_cloud);
    }
    if (profiler) profiler->stopTimer("merging");
}

void PerceptionPipeline::aggregateDuplicates(
    const std::vector<Cone>& candidate_cones, 
    std::vector<Cone>& final_cones, 
    const PipelineConfig& config, 
    PerformanceProfiler* profiler) {

    if (profiler) profiler->startTimer("duplicate");
    const float tracking_match_dist = static_cast<float>(config.tracking_match_dist);
    const float MIN_DIST_SQ = tracking_match_dist * tracking_match_dist; 
    std::vector<bool> candidate_merged(candidate_cones.size(), false);

    for (size_t i = 0; i < candidate_cones.size(); ++i) {
        if (candidate_merged[i]) continue;
        
        Cone aggregated = candidate_cones[i];
        float sum_x = aggregated.x;
        float sum_y = aggregated.y;
        float sum_z = aggregated.z;
        int count = 1;

        for (size_t j = i + 1; j < candidate_cones.size(); ++j) {
            if (candidate_merged[j]) continue;
            if (candidate_cones[i].split_id != 0 && candidate_cones[i].split_id == candidate_cones[j].split_id) continue;

            float dist_sq = (candidate_cones[i].x - candidate_cones[j].x)*(candidate_cones[i].x - candidate_cones[j].x) +
                            (candidate_cones[i].y - candidate_cones[j].y)*(candidate_cones[i].y - candidate_cones[j].y);
            
            if (dist_sq < MIN_DIST_SQ) {
                sum_x += candidate_cones[j].x;
                sum_y += candidate_cones[j].y;
                sum_z += candidate_cones[j].z;
                if (count == 1) aggregated.cloud.reset(new PointCloud(*candidate_cones[i].cloud));
                *aggregated.cloud += *candidate_cones[j].cloud;
                count++;
                candidate_merged[j] = true;
            }
        }
        
        if (count > 1) {
            aggregated.x = sum_x / count;
            aggregated.y = sum_y / count;
            aggregated.z = sum_z / count;
            aggregated.range = std::sqrt(aggregated.x*aggregated.x + aggregated.y*aggregated.y);
            aggregated.bearing = std::atan2(aggregated.y, aggregated.x);
        }
        
        final_cones.push_back(aggregated);
    }
    if (profiler) profiler->stopTimer("duplicate");
}

} // namespace lidar_perception
