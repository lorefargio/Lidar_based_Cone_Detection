#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "clustering/clusterer_factory.hpp"
#include "estimation/cone_estimator.hpp"
#include "filtering/point_filters.hpp"
#include "utils/point_time_reader.hpp"

using namespace lidar_perception;

namespace {
PointT point(float x, float y, float z, uint16_t ring = 0) {
    PointT p; p.x = x; p.y = y; p.z = z; p.ring = ring; p.intensity = 10; p.timestamp = 0;
    return p;
}

/// Points a 40-ring LiDAR with 0.4 deg firings would return from a vertical cylinder.
void addCone(PointCloud& cloud, float cx, float cy, float radius = 0.11f, float height = 0.3f) {
    const float range = std::hypot(cx, cy), bearing = std::atan2(cy, cx);
    for (int ring = 6; ring < 30; ++ring) {
        const float elev = (2.0f - 0.33f * (ring - 5)) * M_PI / 180.0f;
        for (int k = -20; k <= 20; ++k) {
            const float da = k * 0.4f * M_PI / 180.0f;
            const float side = range * std::sin(da);
            if (std::abs(side) > radius) continue;
            const float r = range * std::cos(da) - std::sqrt(radius * radius - side * side);
            const float z = r * std::tan(elev);
            if (z < -0.52f || z > -0.52f + height) continue;
            cloud.push_back(point(r * std::cos(bearing + da), r * std::sin(bearing + da), z, ring));
        }
    }
}
} // namespace

TEST(PointFilters, CropRemovesInvalidPoints) {
    // Regression: with -ffast-math alone std::isfinite is always true.
    PointCloud c;
    c.push_back(point(5, 0, 0));
    c.push_back(point(std::numeric_limits<float>::quiet_NaN(), 0, 0));
    c.push_back(point(5, 0, std::numeric_limits<float>::infinity()));
    c.push_back(point(0, 0, 0));
    c.push_back(point(30, 0, 0));
    cropRange(c, 0.25f, 25.0f);
    EXPECT_EQ(c.size(), 1u);
}

TEST(PointFilters, DuplicateReturns) {
    PointCloud c;
    for (int block = 0; block < 2; ++block)
        for (uint16_t ring = 0; ring < 3; ++ring)
            c.push_back(point(5.0f + (block == 1 && ring == 1 ? 0.5f : 0.0f), 1.0f, 0.1f * ring, ring));
    removeDuplicateReturns(c);
    EXPECT_EQ(c.size(), 4u);  // three rings plus the one whose second return differs
}

TEST(PointTimeReader, DriverConventions) {
    using sensor_msgs::msg::PointField;
    sensor_msgs::msg::PointCloud2 msg;
    msg.point_step = 13;  // unaligned on purpose
    msg.data.resize(26);
    PointField f; f.offset = 5; f.count = 1;
    auto read = [&](const char* name, uint8_t type, auto value) {
        f.name = name; f.datatype = type; msg.fields = {f};
        std::memcpy(msg.data.data() + 13 + 5, &value, sizeof(value));
        return PointTimeReader(msg, 1000000000.0, 10.0)(1);
    };
    EXPECT_NEAR(read("timestamp", PointField::FLOAT64, 1776248551.25), 1776248541.25, 1e-6);
    EXPECT_NEAR(read("timestamp", PointField::FLOAT64, 1776248551.25e9), 1776248541.25, 1e-6);
    EXPECT_NEAR(read("timestamp", PointField::FLOAT64, 946684800.5), 946684790.5, 1e-6);  // clock starting in 2000
    EXPECT_NEAR(read("time", PointField::FLOAT32, 0.05f), 1000000000.05, 1e-6);
    EXPECT_NEAR(read("t", PointField::UINT32, uint32_t{50000000}), 1000000000.05, 1e-6);
}

class Clustering : public ::testing::TestWithParam<const char*> {};

TEST_P(Clustering, SeparatesCones) {
    PipelineConfig cfg;
    cfg.clustering_algorithm = GetParam();
    auto clusterer = ClustererFactory::create(cfg);
    PointCloudPtr cloud(new PointCloud);
    addCone(*cloud, 0.0f, 6.0f);
    addCone(*cloud, 1.2f, 6.0f);   // regression: hdbscan joined cones with no distance limit
    addCone(*cloud, -3.0f, 9.0f);
    std::vector<PointCloudPtr> clusters;
    clusterer->cluster(cloud, clusters);
    ASSERT_EQ(clusters.size(), 3u);
    size_t total = 0;
    for (const auto& c : clusters) total += c->size();
    EXPECT_EQ(total, cloud->size());
}

INSTANTIATE_TEST_SUITE_P(All, Clustering, ::testing::Values("grid", "euclidean", "dbscan", "hdbscan", "depth"));

namespace {
/// Visible side of a cone lying on the ground: the base, 0.23 m wide, at (bx, y) and the tip 0.32 m to the right.
void addFallenCone(PointCloud& cloud, float bx, float y) {
    for (float along = 0.0f; along <= 0.32f; along += 0.025f) {
        const float radius = 0.115f * (1.0f - along / 0.4f);
        for (int k = 0; k <= 4; ++k) {
            const float a = M_PI * k / 4.0f;
            cloud.push_back(point(bx + along, y - radius * std::sin(a), -0.40f - radius * std::cos(a)));
        }
    }
}

/// Visible side of an upright cone with the tip on the axis.
void addUprightCone(PointCloud& cloud, float cx, float cy, float base_radius, float height) {
    for (float z = 0.02f; z <= height; z += 0.04f) {
        const float radius = base_radius * (1.0f - 0.8f * z / height);
        for (int k = 0; k <= 6; ++k) {
            const float a = M_PI * k / 6.0f;
            cloud.push_back(point(cx + radius * std::cos(a), cy - radius * std::sin(a), -0.52f + z));
        }
    }
}

ConeEstimator::Config nodeConfig() {
    ConeEstimator::Config c;
    c.max_linearity = 0.88f; c.max_height = 0.8f; c.max_width = 0.5f; c.min_points_at_10m = 5;
    return c;
}
} // namespace

TEST(ConeEstimator, LargeConeIsNotAPost) {
    ConeEstimator estimator(nodeConfig());
    PointCloudPtr cone(new PointCloud), post(new PointCloud);
    addUprightCone(*cone, 0, 6, 0.10f, 0.50f);  // as wide as the cones in the April bag
    const Cone large = estimator.estimate(cone);
    ASSERT_GT(large.features.linearity, 0.88f);  // otherwise the test proves nothing
    EXPECT_EQ(large.features.rejection_reason, "NONE");

    for (float z = 0; z <= 0.75f; z += 0.03f) {
        for (int k = 0; k <= 6; ++k) post->push_back(point(0.06f * std::cos(M_PI * k / 6), 6 - 0.06f * std::sin(M_PI * k / 6), -0.5f + z));
    }
    EXPECT_EQ(estimator.estimate(post).features.rejection_reason, "PCA_LINEARITY");
}

TEST(ConeEstimator, SplitsStandingFromFallenCone) {
    ConeEstimator estimator(nodeConfig());
    PointCloudPtr pair(new PointCloud);
    addUprightCone(*pair, 0.0f, 5, 0.11f, 0.30f);
    addFallenCone(*pair, 0.13f, 5);
    const Cone rejected = estimator.estimate(pair);
    ASSERT_LT(rejected.confidence, 0.5f);
    const auto cones = estimator.split(rejected, pair);
    ASSERT_GE(cones.size(), 1u);
    EXPECT_NEAR(cones[0].x, 0.0f, 0.05f);
}

TEST(ConeEstimator, DoesNotSplitWallsOrSingleCones) {
    ConeEstimator estimator(nodeConfig());
    PointCloudPtr kerb(new PointCloud), fallen(new PointCloud);
    for (float x = 0; x <= 0.7f; x += 0.02f) for (float z = 0; z <= 0.24f; z += 0.04f) kerb->push_back(point(x, 5, -0.5f + z));
    EXPECT_TRUE(estimator.split(estimator.estimate(kerb), kerb).empty());
    addFallenCone(*fallen, 0, 5);
    EXPECT_TRUE(estimator.split(estimator.estimate(fallen), fallen).empty());
}
