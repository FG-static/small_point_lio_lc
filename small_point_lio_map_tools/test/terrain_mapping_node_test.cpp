#include "small_point_lio_map_tools/terrain_mapping_node.hpp"

#include <gtest/gtest.h> // GoogleTest GTest

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace small_point_lio_map_tools {

class TerrainMappingTestPeer {

public:

    static bool processCloud(
        TerrainMappingNode & node,
        const sensor_msgs::msg::PointCloud2 & cloud,
        const OdomSample & odom,
        std::vector<TerrainPoint> & filtered_points,
        bool * ground_support_updated = nullptr
    ) {

        return node.processSynchronizedCloud(
            cloud,
            odom,
            filtered_points,
            ground_support_updated);
    }

    static std::optional<TerrainCell> cellAt(
        TerrainMappingNode & node,
        const double x,
        const double y
    ) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        std::size_t cell_index = 0U;
        if (!node.worldToGridLocked(x, y, cell_index))
            return std::nullopt;
        return node.terrain_grid_.at(cell_index);
    }

    static std::size_t observedCellCount(TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return static_cast<std::size_t>(std::count_if(
            node.terrain_grid_.cbegin(),
            node.terrain_grid_.cend(),
            [](const TerrainCell & cell) {
                return cell.observed;
            }));
    }

    static std::size_t supportCellCount(TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return static_cast<std::size_t>(std::count_if(
            node.terrain_grid_.cbegin(),
            node.terrain_grid_.cend(),
            [](const TerrainCell & cell) {
                return cell.support_valid;
            }));
    }

    static std::size_t groundCellCount(TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return static_cast<std::size_t>(std::count_if(
            node.terrain_grid_.cbegin(),
            node.terrain_grid_.cend(),
            [](const TerrainCell & cell) {
                return cell.ground_valid;
            }));
    }

    static std::size_t obstacleCellCount(TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return static_cast<std::size_t>(std::count_if(
            node.terrain_grid_.cbegin(),
            node.terrain_grid_.cend(),
            [&node](const TerrainCell & cell) {
                return cell.obstacle_low_count + cell.obstacle_high_count >=
                    node.min_obstacle_points_;
            }));
    }

    static void configureGroundSupport(TerrainMappingNode & node) {

        node.base_to_ground_height_ = 0.30;
        node.ground_height_initialized_ = true;
        node.seed_radius_ = 0.80;
        node.seed_height_tolerance_ = 0.15;
        node.seed_min_cells_ = 3U;
        node.ground_layer_min_points_ = 1U;
        node.propagation_max_slope_deg_ = 25.0;
        node.propagation_height_tolerance_ = 0.02;
        node.max_ground_step_ = 0.10;
        node.ground_update_period_ns_ = 100000000LL;
        node.ground_support_hold_time_ns_ = 500000000LL;
        node.pca_radius_ = 0.30;
        node.pca_min_cells_ = 8U;
        node.max_plane_residual_ = 0.05;
    }

    static void configureGroundInitialization(
        TerrainMappingNode & node,
        const double hint,
        const double search_half_range
    ) {

        node.ground_height_hint_ = hint;
        node.ground_height_search_half_range_ = search_half_range;
        node.ground_init_fit_radius_ = 2.50;
        node.ground_init_duration_sec_ = 0.0;
        node.ground_layer_min_points_ = 1U;
        node.ground_height_initialized_ = false;
        node.base_to_ground_height_ = 0.0;
        node.ground_initialization_start_stamp_ns_ = -1;
        node.initial_ground_plane_valid_ = false;
        node.pca_min_cells_ = 8U;
        node.max_plane_residual_ = 0.05;
    }

    static bool groundHeightInitialized(const TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return node.ground_height_initialized_;
    }

    static double baseToGroundHeight(const TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return node.base_to_ground_height_;
    }

    static bool initialGroundPlaneValid(const TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return node.initial_ground_plane_valid_;
    }

    static TerrainPoint initialGroundPlaneAnchor(
        const TerrainMappingNode & node
    ) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return node.initial_ground_plane_.anchor;
    }

    static std::size_t initialGroundPlaneSampleCount(
        const TerrainMappingNode & node
    ) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return node.initial_ground_plane_.sample_count;
    }

    static void configureGroundFit(
        TerrainMappingNode & node,
        const double radius,
        const std::size_t min_cells
    ) {

        node.pca_radius_ = radius;
        node.pca_min_cells_ = min_cells;
        node.max_plane_residual_ = 0.05;
    }

    static void configureObstacleExtraction(TerrainMappingNode & node) {

        node.min_obstacle_height_ = 0.08;
        node.robot_height_h1_ = 1.50;
        node.robot_height_h2_ = 0.80;
        node.robot_form_ = RobotForm::kH1;
        node.obstacle_ground_search_radius_ = 0.30;
        node.min_obstacle_points_ = 3U;
        node.obstacle_hold_time_ns_ = 500000000LL;
    }

    static void configureTraversability(
        TerrainMappingNode & node,
        const double preferred_slope_deg,
        const double lethal_slope_deg
    ) {

        node.preferred_slope_deg_ = preferred_slope_deg;
        node.lethal_slope_deg_ = lethal_slope_deg;
    }

    static std::int8_t traversabilityCost(
        const TerrainMappingNode & node,
        const TerrainCell & cell
    ) {

        return node.computeTraversabilityCost(cell, node.robot_form_);
    }

    static void setForm(
        TerrainMappingNode & node,
        const RobotForm form
    ) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        node.robot_form_ = form;
    }

    static void setLethalDilation(
        TerrainMappingNode & node,
        const std::size_t cells
    ) {

        node.covered_lethal_dilation_cells_ = cells;
    }

    static bool coveredForForm(
        const TerrainMappingNode & node,
        const TerrainCell & cell,
        const RobotForm form
    ) {

        return node.coveredTraversableForForm(cell, form);
    }

    static void updateLethalDilation(TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        node.updateLethalDilationLocked();
    }

    static std::vector<TerrainMappingNode::ExtractedCoveredRegion>
    extractedRegions(const TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return node.extracted_regions_;
    }

    static void configureCoveredCandidates(
        TerrainMappingNode & node,
        const std::size_t ceiling_min_points = 2U,
        const double z_layer_merge_threshold = 0.10
    ) {

        node.min_obstacle_height_ = 0.08;
        node.robot_height_h1_ = 1.50;
        node.robot_height_h2_ = 0.80;
        node.robot_form_ = RobotForm::kH1;
        node.ceiling_min_points_ = ceiling_min_points;
        node.z_layer_merge_threshold_ = z_layer_merge_threshold;
        node.clearance_margin_ = 0.10;
        node.clearance_visualization_max_height_ = 2.50;
    }

    static void updateCeilingCandidate(
        const TerrainMappingNode & node,
        TerrainCell & cell
    ) {

        node.updateCeilingCandidate(cell);
    }

    static std::int8_t clearanceMapValue(
        const TerrainMappingNode & node,
        const TerrainCell & cell
    ) {

        return node.computeClearanceMapValue(cell);
    }

    static std::int8_t coveredMapValue(
        const TerrainMappingNode & node,
        const TerrainCell & cell
    ) {

        return node.computeCoveredMapValue(cell);
    }

    static std::optional<std::int8_t> coveredMapValueAt(
        TerrainMappingNode & node,
        const double x,
        const double y
    ) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        std::size_t cell_index = 0U;
        if (!node.worldToGridLocked(x, y, cell_index))
            return std::nullopt;
        return node.computeCoveredMapValue(node.terrain_grid_.at(cell_index));
    }

    static std::optional<std::int8_t> traversabilityMapValueAt(
        TerrainMappingNode & node,
        const double x,
        const double y
    ) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        std::size_t cell_index = 0U;
        if (!node.worldToGridLocked(x, y, cell_index))
            return std::nullopt;
        return node.computeTraversabilityCost(
                node.terrain_grid_.at(cell_index), node.robot_form_);
    }

    static std::int8_t navCost(
        const TerrainMappingNode & node,
        const TerrainCell & cell
    ) {

        return node.computeNavCost(cell);
    }

    static std::int8_t navCostPermissive(
        const TerrainMappingNode & node,
        const TerrainCell & cell
    ) {

        return node.computeNavCostPermissive(cell);
    }

    static std::optional<std::int8_t> navCostAt(
        TerrainMappingNode & node,
        const double x,
        const double y
    ) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        std::size_t cell_index = 0U;
        if (!node.worldToGridLocked(x, y, cell_index))
            return std::nullopt;
        return node.computeNavCost(node.terrain_grid_.at(cell_index));
    }

    static std::optional<std::int8_t> navCostPermissiveAt(
        TerrainMappingNode & node,
        const double x,
        const double y
    ) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        std::size_t cell_index = 0U;
        if (!node.worldToGridLocked(x, y, cell_index))
            return std::nullopt;
        return node.computeNavCostPermissive(node.terrain_grid_.at(cell_index));
    }

    static std::optional<std::int8_t> keepoutValueAt(
        TerrainMappingNode & node,
        const double x,
        const double y
    ) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        std::size_t cell_index = 0U;
        if (!node.worldToGridLocked(x, y, cell_index))
            return std::nullopt;
        std::vector<std::int8_t> data;
        node.fillCoveredKeepoutLocked(data);
        if (cell_index >= data.size())
            return std::nullopt;
        return data[cell_index];
    }

    static void extractCoveredFeatures(TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        node.updateCoveredFeaturesLocked();
    }

    static std::size_t extractedRegionCount(const TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return node.extracted_regions_.size();
    }

    static std::size_t extractedPortalCount(const TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return node.extracted_portals_.size();
    }

    static std::optional<TerrainMappingNode::ExtractedPortal> portalNear(
        const TerrainMappingNode & node,
        const double x,
        const double y,
        const double radius
    ) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        const double radius_sq = radius * radius;
        const TerrainMappingNode::ExtractedPortal *best = nullptr;
        double best_distance_sq = radius_sq;
        for (const auto &portal : node.extracted_portals_) {

            const double dx = portal.x - x;
            const double dy = portal.y - y;
            const double distance_sq = dx * dx + dy * dy;
            if (distance_sq > best_distance_sq)
                continue;
            best_distance_sq = distance_sq;
            best = &portal;
        }
        if (!best)
            return std::nullopt;
        return *best;
    }

    static void configureNavFeatures(
        TerrainMappingNode & node,
        const double footprint_width = 0.50,
        const std::size_t keepout_inflation_cells = 1U
    ) {

        node.robot_footprint_width_ = footprint_width;
        node.min_covered_region_area_ = 0.0;
        node.feature_track_distance_ = 1.50;
        node.covered_keepout_inflation_cells_ = keepout_inflation_cells;
        node.covered_keepout_enable_ = true;
    }

    static bool gridInitialized(const TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return node.terrain_grid_initialized_;
    }

    static double originX(const TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.terrain_mutex_);
        return node.terrain_origin_x_;
    }

    static void onCloud(
        TerrainMappingNode & node,
        const sensor_msgs::msg::PointCloud2 & cloud
    ) {

        node.onCloud(
            std::make_shared<sensor_msgs::msg::PointCloud2>(cloud));
    }

    static void onOdomNanoseconds(
        TerrainMappingNode & node,
        const std::int64_t stamp_ns,
        const double position_x = 0.0
    ) {

        auto msg = std::make_shared<nav_msgs::msg::Odometry>();
        msg->header.frame_id = "odom";
        msg->header.stamp.sec = static_cast<std::int32_t>(
            stamp_ns / 1000000000LL);
        msg->header.stamp.nanosec = static_cast<std::uint32_t>(
            stamp_ns % 1000000000LL);
        msg->child_frame_id = "base_link";
        msg->pose.pose.position.x = position_x;
        msg->pose.pose.orientation.w = 1.0;
        node.onOdom(msg);
    }

    static void onOdom(
        TerrainMappingNode & node,
        const std::int32_t seconds
    ) {

        onOdomNanoseconds(
            node,
            static_cast<std::int64_t>(seconds) * 1000000000LL);
    }

    static void configureSynchronization(
        TerrainMappingNode & node,
        const std::size_t max_pending_cloud_size,
        const std::int64_t max_sync_delay_ns
    ) {

        node.max_pending_cloud_size_ = max_pending_cloud_size;
        node.max_sync_delay_ns_ = max_sync_delay_ns;
    }

    static std::size_t pendingCloudCount(const TerrainMappingNode & node) {

        std::lock_guard<std::mutex> lock(node.sync_mutex_);
        return node.pending_clouds_.size();
    }

    static std::int64_t oldestPendingCloudStamp(
        const TerrainMappingNode & node
    ) {

        std::lock_guard<std::mutex> lock(node.sync_mutex_);
        return node.pending_clouds_.empty()
            ? -1
            : node.pending_clouds_.front().stamp_ns;
    }
};

namespace {

void setStamp(
    builtin_interfaces::msg::Time & stamp,
    const std::int64_t stamp_ns
) {

    stamp.sec = static_cast<std::int32_t>(stamp_ns / 1000000000LL);
    stamp.nanosec = static_cast<std::uint32_t>(stamp_ns % 1000000000LL);
}

sensor_msgs::msg::PointCloud2 makeCloud(
    const std::vector<TerrainPoint> & points,
    const std::int64_t stamp_ns = 1000000000LL
) {

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "odom";
    setStamp(cloud.header.stamp, stamp_ns);

    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
    for (const auto &point : points) {

        *iter_x = point.x;
        *iter_y = point.y;
        *iter_z = point.z;
        ++ iter_x;
        ++ iter_y;
        ++ iter_z;
    }
    cloud.is_dense = false;
    return cloud;
}

OdomSample makeOdom(
    const double x,
    const double y,
    const std::int64_t stamp_ns = 1000000000LL
) {

    OdomSample odom;
    odom.stamp_ns = stamp_ns;
    odom.position_x = x;
    odom.position_y = y;
    odom.position_z = 0.0;
    odom.orientation_w = 1.0;
    return odom;
}

std::vector<TerrainPoint> makePlaneGrid(const float slope_tangent) {

    std::vector<TerrainPoint> points;
    for (int y_index = -4; y_index <= 4; ++ y_index) {

        for (int x_index = 0; x_index < 9; ++ x_index) {

            const float x = 0.45F + 0.10F * static_cast<float>(x_index);
            const float y = 0.05F + 0.10F * static_cast<float>(y_index);
            points.push_back({
                x,
                y,
                (x - 0.45F) * slope_tangent});
        }
    }
    return points;
}

std::vector<TerrainPoint> makeTunnelEntranceCloud(
    const bool thick_ceiling = false
) {

    std::vector<TerrainPoint> points;
    for (int y_index = -15; y_index <= 15; ++y_index) {

        for (int x_index = -15; x_index <= 35; ++x_index) {

            const float x = 0.05F + 0.10F * static_cast<float>(x_index);
            const float y = 0.05F + 0.10F * static_cast<float>(y_index);
            points.push_back({x, y, 0.0F});

            const bool inside_tunnel = x >= 1.05F && std::abs(y) <= 0.55F;
            if (inside_tunnel) {

                if (thick_ceiling) {

                    // 三个高度命中被同一层合并，形成有厚度的顶部候选。
                    points.push_back({x, y, 1.70F});
                    points.push_back({x, y, 1.90F});
                    points.push_back({x, y, 2.10F});
                } else {

                    points.push_back({x, y, 2.00F});
                    points.push_back({x, y, 2.02F});
                }
            }

            const bool entrance_wall = std::abs(x - 1.05F) < 0.01F &&
                std::abs(y) >= 0.65F;
            const bool side_wall = x >= 1.05F &&
                std::abs(std::abs(y) - 0.65F) < 0.01F;
            if (!entrance_wall && !side_wall)
                continue;

            for (int z_index = 1; z_index <= 7; ++z_index) {

                points.push_back({
                    x,
                    y,
                    0.20F * static_cast<float>(z_index)});
            }
        }
    }
    return points;
}

// 与 makeTunnelEntranceCloud 相同的几何，但顶部高度可调：
// 用于双形态净空判定（h2-only 隧洞、h2 也过不去的低洞）。
std::vector<TerrainPoint> makeTunnelWithCeilingCloud(const float ceiling_z) {

    std::vector<TerrainPoint> points;
    for (int y_index = -15; y_index <= 15; ++y_index) {

        for (int x_index = -15; x_index <= 35; ++x_index) {

            const float x = 0.05F + 0.10F * static_cast<float>(x_index);
            const float y = 0.05F + 0.10F * static_cast<float>(y_index);
            points.push_back({x, y, 0.0F});

            const bool inside_tunnel = x >= 1.05F && std::abs(y) <= 0.55F;
            if (inside_tunnel) {

                points.push_back({x, y, ceiling_z});
                points.push_back({x, y, ceiling_z + 0.02F});
            }

            const bool entrance_wall = std::abs(x - 1.05F) < 0.01F &&
                std::abs(y) >= 0.65F;
            const bool side_wall = x >= 1.05F &&
                std::abs(std::abs(y) - 0.65F) < 0.01F;
            if (!entrance_wall && !side_wall)
                continue;

            for (int z_index = 1; z_index <= 7; ++z_index) {

                points.push_back({
                    x,
                    y,
                    0.20F * static_cast<float>(z_index)});
            }
        }
    }
    return points;
}

// 墙上一条 1 m 宽、1 格深的薄门槛：净空 1.2 m 落在 [h2+margin, h1+margin)。
// 面积 0.09 m²（9 格）低于默认最小区域面积，但 h1 过不去，应豁免。
std::vector<TerrainPoint> makeThinThresholdCloud() {

    std::vector<TerrainPoint> points;
    for (int y_index = -12; y_index <= 12; ++y_index) {

        for (int x_index = -10; x_index <= 12; ++x_index) {

            const float x = 0.05F + 0.10F * static_cast<float>(x_index);
            const float y = 0.05F + 0.10F * static_cast<float>(y_index);
            points.push_back({x, y, 0.0F});

            // 墙：x = 1.05 一列，中间留 1 m 宽开口（|y| <= 0.45）。
            const bool wall = std::abs(x - 1.05F) < 0.01F &&
                std::abs(y) >= 0.55F;
            if (wall) {

                for (int z_index = 1; z_index <= 7; ++z_index) {

                    points.push_back({
                        x,
                        y,
                        0.20F * static_cast<float>(z_index)});
                }
            }

            // 门槛顶：开口内 x = 1.05 一列，净空 1.2 m。
            const bool threshold_top = std::abs(y) <= 0.45F &&
                std::abs(x - 1.05F) < 0.01F;
            if (threshold_top) {

                points.push_back({x, y, 1.20F});
                points.push_back({x, y, 1.22F});
            }
        }
    }
    return points;
}

}  // namespace

class TerrainMappingNodeTest : public ::testing::Test {

protected:

    static void SetUpTestSuite() {

        if (!rclcpp::ok()) {

            rclcpp::init(0, nullptr);
        }
    }

    static void TearDownTestSuite() {

        if (rclcpp::ok()) {

            rclcpp::shutdown();
        }
    }
};

TEST_F(TerrainMappingNodeTest, MatchesCloudWhenOdomArrivesFirst) {

    auto node = std::make_shared<TerrainMappingNode>();
    constexpr std::int64_t kStampNs = 1000000000LL;

    TerrainMappingTestPeer::onOdomNanoseconds(*node, kStampNs);
    TerrainMappingTestPeer::onCloud(
        *node,
        makeCloud({{1.0F, 0.0F, 0.0F}}, kStampNs));

    EXPECT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 0U);
    EXPECT_TRUE(TerrainMappingTestPeer::gridInitialized(*node));
    EXPECT_EQ(TerrainMappingTestPeer::observedCellCount(*node), 1U);
}

TEST_F(TerrainMappingNodeTest, MatchesPendingCloudWhenOdomArrivesLater) {

    auto node = std::make_shared<TerrainMappingNode>();
    constexpr std::int64_t kStampNs = 1000000000LL;

    TerrainMappingTestPeer::onCloud(
        *node,
        makeCloud({{1.0F, 0.0F, 0.0F}}, kStampNs));
    EXPECT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 1U);
    EXPECT_FALSE(TerrainMappingTestPeer::gridInitialized(*node));

    TerrainMappingTestPeer::onOdomNanoseconds(*node, kStampNs);

    EXPECT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 0U);
    EXPECT_TRUE(TerrainMappingTestPeer::gridInitialized(*node));
    EXPECT_EQ(TerrainMappingTestPeer::observedCellCount(*node), 1U);
}

TEST_F(TerrainMappingNodeTest, WaitsForOdomToCatchUpBeforeApproximateMatch) {

    auto node = std::make_shared<TerrainMappingNode>();
    constexpr std::int64_t kCloudStampNs = 1040000000LL;

    TerrainMappingTestPeer::onOdomNanoseconds(
        *node,
        1000000000LL,
        0.0);
    TerrainMappingTestPeer::onCloud(
        *node,
        makeCloud({{4.0F, 0.0F, 0.0F}}, kCloudStampNs));

    EXPECT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 1U);
    EXPECT_FALSE(TerrainMappingTestPeer::gridInitialized(*node));

    TerrainMappingTestPeer::onOdomNanoseconds(
        *node,
        1050000000LL,
        3.0);

    EXPECT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 0U);
    EXPECT_TRUE(TerrainMappingTestPeer::gridInitialized(*node));
    EXPECT_NEAR(TerrainMappingTestPeer::originX(*node), -7.0, 1e-6);
}

TEST_F(TerrainMappingNodeTest, ExpiresCloudAfterOdomPassesSyncTolerance) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureSynchronization(
        *node,
        20U,
        50000000LL);

    TerrainMappingTestPeer::onCloud(
        *node,
        makeCloud({{1.0F, 0.0F, 0.0F}}, 1000000000LL));
    ASSERT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 1U);

    TerrainMappingTestPeer::onOdomNanoseconds(*node, 1050000001LL);

    EXPECT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 0U);
    EXPECT_FALSE(TerrainMappingTestPeer::gridInitialized(*node));
}

TEST_F(TerrainMappingNodeTest, MatchesCloudAtExactSyncTolerance) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureSynchronization(
        *node,
        20U,
        50000000LL);

    TerrainMappingTestPeer::onCloud(
        *node,
        makeCloud({{1.0F, 0.0F, 0.0F}}, 1000000000LL));
    TerrainMappingTestPeer::onOdomNanoseconds(*node, 1050000000LL);

    EXPECT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 0U);
    EXPECT_TRUE(TerrainMappingTestPeer::gridInitialized(*node));
    EXPECT_EQ(TerrainMappingTestPeer::observedCellCount(*node), 1U);
}

TEST_F(TerrainMappingNodeTest, MatchesOutOfOrderPendingCloudsByStamp) {

    auto node = std::make_shared<TerrainMappingNode>();

    TerrainMappingTestPeer::onCloud(
        *node,
        makeCloud({{2.0F, 0.0F, 0.0F}}, 1020000000LL));
    TerrainMappingTestPeer::onCloud(
        *node,
        makeCloud({{1.0F, 0.0F, 0.0F}}, 1000000000LL));
    ASSERT_EQ(
        TerrainMappingTestPeer::oldestPendingCloudStamp(*node),
        1000000000LL);

    TerrainMappingTestPeer::onOdomNanoseconds(*node, 1000000000LL);
    EXPECT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 1U);
    EXPECT_EQ(TerrainMappingTestPeer::observedCellCount(*node), 1U);

    TerrainMappingTestPeer::onOdomNanoseconds(*node, 1020000000LL);
    EXPECT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 0U);
    EXPECT_EQ(TerrainMappingTestPeer::observedCellCount(*node), 2U);
}

TEST_F(TerrainMappingNodeTest, BoundsPendingCloudQueue) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureSynchronization(
        *node,
        2U,
        50000000LL);

    TerrainMappingTestPeer::onCloud(
        *node,
        makeCloud({{1.0F, 0.0F, 0.0F}}, 1000000000LL));
    TerrainMappingTestPeer::onCloud(
        *node,
        makeCloud({{1.0F, 0.0F, 0.0F}}, 1100000000LL));
    TerrainMappingTestPeer::onCloud(
        *node,
        makeCloud({{1.0F, 0.0F, 0.0F}}, 1200000000LL));

    EXPECT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 2U);
    EXPECT_EQ(
        TerrainMappingTestPeer::oldestPendingCloudStamp(*node),
        1100000000LL);
}

TEST_F(TerrainMappingNodeTest, ConsumesMatchedCloudOnlyOnce) {

    auto node = std::make_shared<TerrainMappingNode>();
    constexpr std::int64_t kStampNs = 1000000000LL;

    TerrainMappingTestPeer::onCloud(
        *node,
        makeCloud({{1.0F, 0.0F, 0.0F}}, kStampNs));
    TerrainMappingTestPeer::onOdomNanoseconds(*node, kStampNs);

    const auto first_cell = TerrainMappingTestPeer::cellAt(*node, 1.0, 0.0);
    ASSERT_TRUE(first_cell.has_value());
    ASSERT_EQ(first_cell->point_count, 1U);

    TerrainMappingTestPeer::onOdomNanoseconds(*node, kStampNs);

    const auto second_cell = TerrainMappingTestPeer::cellAt(*node, 1.0, 0.0);
    ASSERT_TRUE(second_cell.has_value());
    EXPECT_EQ(second_cell->point_count, 1U);
}

TEST_F(TerrainMappingNodeTest, FiltersPointsAndStoresZStatistics) {

    auto node = std::make_shared<TerrainMappingNode>();
    const std::vector<TerrainPoint> points{
        {1.00F, 0.00F, 0.20F},
        {1.04F, 0.00F, 0.25F},
        {0.10F, 0.10F, 0.00F},
        {30.00F, 0.00F, 0.00F},
        {std::numeric_limits<float>::quiet_NaN(), 0.00F, 0.00F},
    };

    std::vector<TerrainPoint> filtered_points;
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(points),
        makeOdom(0.0, 0.0),
        filtered_points)
    );

    ASSERT_EQ(filtered_points.size(), 2U);
    EXPECT_TRUE(TerrainMappingTestPeer::gridInitialized(*node));
    EXPECT_EQ(TerrainMappingTestPeer::observedCellCount(*node), 1U);

    const auto cell = TerrainMappingTestPeer::cellAt(*node, 1.0, 0.0);
    ASSERT_TRUE(cell.has_value());
    EXPECT_TRUE(cell->observed);
    EXPECT_EQ(cell->point_count, 2U);
    EXPECT_EQ(cell->z_layer_count, 1U);
    EXPECT_NEAR(cell->z_sum, 0.45, 1e-6);
    EXPECT_NEAR(cell->min_z, 0.20F, 1e-6F);
    EXPECT_NEAR(cell->max_z, 0.25F, 1e-6F);
}

TEST_F(TerrainMappingNodeTest, RollsMapAndPreservesOverlap) {

    auto node = std::make_shared<TerrainMappingNode>();
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({{1.0F, 0.0F, 0.0F}}),
        makeOdom(0.0, 0.0),
        filtered_points));
    EXPECT_NEAR(TerrainMappingTestPeer::originX(*node), -10.0, 1e-6);

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({{4.0F, 0.0F, 0.0F}}),
        makeOdom(3.0, 0.0),
        filtered_points));
    EXPECT_NEAR(TerrainMappingTestPeer::originX(*node), -7.0, 1e-6);
    const auto preserved_cell =
        TerrainMappingTestPeer::cellAt(*node, 1.0, 0.0);
    ASSERT_TRUE(preserved_cell.has_value());
    EXPECT_TRUE(preserved_cell->observed);
    EXPECT_EQ(TerrainMappingTestPeer::observedCellCount(*node), 2U);

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({{31.0F, 0.0F, 0.0F}}),
        makeOdom(30.0, 0.0),
        filtered_points));
    EXPECT_NEAR(TerrainMappingTestPeer::originX(*node), 20.0, 1e-6);
    EXPECT_FALSE(TerrainMappingTestPeer::cellAt(*node, 1.0, 0.0).has_value());
    EXPECT_EQ(TerrainMappingTestPeer::observedCellCount(*node), 1U);
}

TEST_F(TerrainMappingNodeTest, TimeResetClearsTerrainMap) {

    auto node = std::make_shared<TerrainMappingNode>();
    std::vector<TerrainPoint> filtered_points;

    TerrainMappingTestPeer::onOdom(*node, 2);
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({{1.0F, 0.0F, 0.0F}}, 2000000000LL),
        makeOdom(0.0, 0.0, 2000000000LL),
        filtered_points));
    ASSERT_TRUE(TerrainMappingTestPeer::gridInitialized(*node));

    TerrainMappingTestPeer::onCloud(
        *node,
        makeCloud({{1.0F, 0.0F, 0.0F}}, 3000000000LL));
    ASSERT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 1U);

    TerrainMappingTestPeer::onOdom(*node, 1);
    EXPECT_FALSE(TerrainMappingTestPeer::gridInitialized(*node));
    EXPECT_EQ(TerrainMappingTestPeer::observedCellCount(*node), 0U);
    EXPECT_EQ(TerrainMappingTestPeer::pendingCloudCount(*node), 0U);
}

TEST_F(TerrainMappingNodeTest, InitializesGroundHeightFromHintBand) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundInitialization(*node, 0.80, 0.30);
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 1.0;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makePlaneGrid(0.0F)),
        odom,
        filtered_points));

    EXPECT_TRUE(TerrainMappingTestPeer::groundHeightInitialized(*node));
    EXPECT_NEAR(TerrainMappingTestPeer::baseToGroundHeight(*node), 1.0, 1e-5);
    EXPECT_TRUE(TerrainMappingTestPeer::initialGroundPlaneValid(*node));
    EXPECT_GT(TerrainMappingTestPeer::supportCellCount(*node), 0U);

    auto moved_odom = makeOdom(1.0, 0.0, 1200000000LL);
    moved_odom.position_z = 1.0;
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makePlaneGrid(0.0F), 1200000000LL),
        moved_odom,
        filtered_points));
    EXPECT_NEAR(
        TerrainMappingTestPeer::initialGroundPlaneAnchor(*node).x,
        1.0,
        1e-5);
    EXPECT_NEAR(
        TerrainMappingTestPeer::initialGroundPlaneAnchor(*node).z,
        0.0,
        1e-5);
}

TEST_F(TerrainMappingNodeTest, DoesNotInitializeOutsideGroundHeightBand) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundInitialization(*node, 0.30, 0.10);
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 1.0;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makePlaneGrid(0.0F)),
        odom,
        filtered_points));

    EXPECT_FALSE(TerrainMappingTestPeer::groundHeightInitialized(*node));
    EXPECT_TRUE(TerrainMappingTestPeer::initialGroundPlaneValid(*node));
    EXPECT_NEAR(
        TerrainMappingTestPeer::initialGroundPlaneAnchor(*node).z,
        0.70,
        1e-5);
    EXPECT_EQ(
        TerrainMappingTestPeer::initialGroundPlaneSampleCount(*node),
        0U);
    EXPECT_EQ(TerrainMappingTestPeer::supportCellCount(*node), 0U);
}

// 测试从机器人种子传播平坦地面
TEST_F(TerrainMappingNodeTest, PropagatesFlatGroundFromRobotSeeds) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    const std::vector<TerrainPoint> points{
        {0.45F, 0.05F, 0.0F},
        {0.55F, 0.05F, 0.0F},
        {0.65F, 0.05F, 0.0F},
        {0.75F, 0.05F, 0.0F},
        {0.85F, 0.05F, 0.0F},
        {0.95F, 0.05F, 0.0F},
        {1.05F, 0.05F, 0.0F},
        {1.15F, 0.05F, 0.0F},
    };
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node, makeCloud(points), odom, filtered_points));

    EXPECT_EQ(TerrainMappingTestPeer::supportCellCount(*node), points.size());
    const auto last_cell = TerrainMappingTestPeer::cellAt(*node, 1.15, 0.05);
    ASSERT_TRUE(last_cell.has_value());
    EXPECT_TRUE(last_cell->support_valid);
    EXPECT_FALSE(last_cell->support_seed);
    EXPECT_NEAR(last_cell->support_z, 0.0F, 1e-6F);
}

// 测试传播 gentle slope
TEST_F(TerrainMappingNodeTest, PropagatesGentleSlope) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    constexpr float kSlopeTangent = 0.176327F;
    std::vector<TerrainPoint> points;
    for (int index = 0; index < 9; ++ index) {

        const float x = 0.45F + 0.10F * static_cast<float>(index);
        points.push_back({x, 0.05F, (x - 0.45F) * kSlopeTangent});
    }
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node, makeCloud(points), odom, filtered_points));

    EXPECT_EQ(TerrainMappingTestPeer::supportCellCount(*node), points.size());
    const auto last_cell = TerrainMappingTestPeer::cellAt(*node, 1.25, 0.05);
    ASSERT_TRUE(last_cell.has_value());
    EXPECT_TRUE(last_cell->support_valid);
    EXPECT_NEAR(last_cell->support_z, 0.80F * kSlopeTangent, 1e-5F);
}

// 测试拒绝断开的盒子顶部
TEST_F(TerrainMappingNodeTest, RejectsDisconnectedBoxTop) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    const std::vector<TerrainPoint> points{
        {0.45F, 0.05F, 0.0F},
        {0.55F, 0.05F, 0.0F},
        {0.65F, 0.05F, 0.0F},
        {0.75F, 0.05F, 0.0F},
        {0.85F, 0.05F, 0.30F},
        {0.95F, 0.05F, 0.30F},
        {1.05F, 0.05F, 0.30F},
    };
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node, makeCloud(points), odom, filtered_points));

    EXPECT_EQ(TerrainMappingTestPeer::supportCellCount(*node), 4U);
    const auto box_cell = TerrainMappingTestPeer::cellAt(*node, 0.85, 0.05);
    ASSERT_TRUE(box_cell.has_value());
    EXPECT_TRUE(box_cell->observed);
    EXPECT_FALSE(box_cell->support_valid);
}

// 测试保持地面未知，没有机器人种子
TEST_F(TerrainMappingNodeTest, KeepsGroundUnknownWithoutRobotSeed) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({{2.05F, 0.05F, 0.0F}}),
        odom,
        filtered_points));

    EXPECT_EQ(TerrainMappingTestPeer::supportCellCount(*node), 0U);
    const auto cell = TerrainMappingTestPeer::cellAt(*node, 2.05, 0.05);
    ASSERT_TRUE(cell.has_value());
    EXPECT_TRUE(cell->observed);
    EXPECT_FALSE(cell->support_valid);
}

TEST_F(TerrainMappingNodeTest, LimitsGroundUpdatesToConfiguredRate) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    const std::vector<TerrainPoint> ground_points{
        {0.45F, 0.05F, 0.0F},
        {0.55F, 0.05F, 0.0F},
        {0.65F, 0.05F, 0.0F},
        {0.75F, 0.05F, 0.0F},
    };
    auto first_odom = makeOdom(0.0, 0.0, 1000000000LL);
    first_odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;
    bool ground_support_updated = false;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(ground_points, first_odom.stamp_ns),
        first_odom,
        filtered_points,
        &ground_support_updated));
    EXPECT_TRUE(ground_support_updated);
    EXPECT_EQ(TerrainMappingTestPeer::supportCellCount(*node), 4U);

    auto early_odom = makeOdom(3.0, 0.0, 1050000000LL);
    early_odom.position_z = 0.30;
    ground_support_updated = true;
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({{4.0F, 0.0F, 1.0F}}, early_odom.stamp_ns),
        early_odom,
        filtered_points,
        &ground_support_updated));

    EXPECT_FALSE(ground_support_updated);
    EXPECT_EQ(TerrainMappingTestPeer::supportCellCount(*node), 4U);
}

TEST_F(TerrainMappingNodeTest, HoldsGroundAcrossBriefSeedFailure) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    const std::vector<TerrainPoint> ground_points{
        {0.45F, 0.05F, 0.0F},
        {0.55F, 0.05F, 0.0F},
        {0.65F, 0.05F, 0.0F},
        {0.75F, 0.05F, 0.0F},
    };
    auto first_odom = makeOdom(0.0, 0.0, 1000000000LL);
    first_odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(ground_points, first_odom.stamp_ns),
        first_odom,
        filtered_points));
    ASSERT_EQ(TerrainMappingTestPeer::supportCellCount(*node), 4U);

    auto failed_odom = makeOdom(3.0, 0.0, 1100000000LL);
    failed_odom.position_z = 0.30;
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({{4.0F, 0.0F, 1.0F}}, failed_odom.stamp_ns),
        failed_odom,
        filtered_points));
    EXPECT_EQ(TerrainMappingTestPeer::supportCellCount(*node), 4U);

    auto expired_odom = makeOdom(3.0, 0.0, 1700000000LL);
    expired_odom.position_z = 0.30;
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({{4.0F, 0.0F, 1.0F}}, expired_odom.stamp_ns),
        expired_odom,
        filtered_points));
    EXPECT_EQ(TerrainMappingTestPeer::supportCellCount(*node), 0U);
}

// 测试拟合水平地面平面
TEST_F(TerrainMappingNodeTest, FitsHorizontalGroundPlane) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makePlaneGrid(0.0F)),
        odom,
        filtered_points));

    EXPECT_GT(TerrainMappingTestPeer::groundCellCount(*node), 0U);
    const auto cell = TerrainMappingTestPeer::cellAt(*node, 0.85, 0.05);
    ASSERT_TRUE(cell.has_value());
    ASSERT_TRUE(cell->ground_valid);
    EXPECT_NEAR(cell->ground_z, 0.0F, 1e-5F);
    EXPECT_NEAR(cell->ground_normal_x, 0.0F, 1e-5F);
    EXPECT_NEAR(cell->ground_normal_y, 0.0F, 1e-5F);
    EXPECT_NEAR(cell->ground_normal_z, 1.0F, 1e-5F);
    EXPECT_NEAR(cell->slope_deg, 0.0F, 1e-4F);
    EXPECT_LT(cell->plane_residual, 1e-5F);
    EXPECT_GT(cell->ground_confidence, 0.5F);
}

// 测试估计10度坡度
TEST_F(TerrainMappingNodeTest, EstimatesTenDegreeSlope) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    constexpr float kSlopeTangent = 0.17632698F;
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makePlaneGrid(kSlopeTangent)),
        odom,
        filtered_points));

    const auto cell = TerrainMappingTestPeer::cellAt(*node, 0.85, 0.05);
    ASSERT_TRUE(cell.has_value());
    ASSERT_TRUE(cell->ground_valid);
    EXPECT_NEAR(cell->ground_z, 0.40F * kSlopeTangent, 1e-4F);
    EXPECT_NEAR(cell->slope_deg, 10.0F, 0.2F);
    EXPECT_LT(cell->ground_normal_x, 0.0F);
    EXPECT_GT(cell->ground_normal_z, 0.0F);
    EXPECT_LT(cell->plane_residual, 1e-5F);
}

// 测试拒绝拟合地面平面
TEST_F(TerrainMappingNodeTest, RejectsGroundFitWithTooFewCells) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    const std::vector<TerrainPoint> points{
        {0.45F, 0.05F, 0.0F},
        {0.55F, 0.05F, 0.0F},
        {0.65F, 0.05F, 0.0F},
        {0.75F, 0.05F, 0.0F},
    };
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node, makeCloud(points), odom, filtered_points));

    EXPECT_EQ(TerrainMappingTestPeer::supportCellCount(*node), points.size());
    EXPECT_EQ(TerrainMappingTestPeer::groundCellCount(*node), 0U);
}

// 测试拒绝拟合地面平面
TEST_F(TerrainMappingNodeTest, RejectsCollinearGroundFit) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureGroundFit(*node, 1.0, 5U);
    std::vector<TerrainPoint> points;
    for (int index = 0; index < 9; ++ index) {

        points.push_back({
            0.45F + 0.10F * static_cast<float>(index),
            0.05F,
            0.0F});
    }
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node, makeCloud(points), odom, filtered_points));

    EXPECT_EQ(TerrainMappingTestPeer::supportCellCount(*node), points.size());
    EXPECT_EQ(TerrainMappingTestPeer::groundCellCount(*node), 0U);
}

TEST_F(TerrainMappingNodeTest, DetectsObstacleAboveFlatGround) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    auto odom = makeOdom(0.0, 0.0, 1000000000LL);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makePlaneGrid(0.0F), odom.stamp_ns),
        odom,
        filtered_points));

    auto obstacle_odom = odom;
    obstacle_odom.stamp_ns = 1010000000LL;
    const std::vector<TerrainPoint> obstacle_points{
        {0.85F, 0.05F, 0.30F},
        {0.85F, 0.05F, 0.31F},
        {0.85F, 0.05F, 0.32F},
    };
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(obstacle_points, obstacle_odom.stamp_ns),
        obstacle_odom,
        filtered_points));

    const auto cell = TerrainMappingTestPeer::cellAt(*node, 0.85, 0.05);
    ASSERT_TRUE(cell.has_value());
    EXPECT_TRUE(cell->obstacle_low_count >= 3U);
    EXPECT_EQ(cell->obstacle_low_count, 3U);
    EXPECT_EQ(cell->obstacle_high_count, 0U);
    EXPECT_NEAR(cell->obstacle_max_height, 0.32F, 1e-4F);
    EXPECT_EQ(TerrainMappingTestPeer::obstacleCellCount(*node), 1U);
}

TEST_F(TerrainMappingNodeTest, DoesNotMarkSlopeAsObstacle) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    constexpr float kSlopeTangent = 0.17632698F;
    auto odom = makeOdom(0.0, 0.0, 1000000000LL);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makePlaneGrid(kSlopeTangent), odom.stamp_ns),
        odom,
        filtered_points));

    auto slope_odom = odom;
    slope_odom.stamp_ns = 1010000000LL;
    const float slope_z = 0.40F * kSlopeTangent;
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({
            {0.85F, 0.05F, slope_z},
            {0.85F, 0.05F, slope_z},
            {0.85F, 0.05F, slope_z}},
            slope_odom.stamp_ns),
        slope_odom,
        filtered_points));

    EXPECT_EQ(TerrainMappingTestPeer::obstacleCellCount(*node), 0U);
}

TEST_F(TerrainMappingNodeTest, RequiresMultipleObstacleHits) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    auto odom = makeOdom(0.0, 0.0, 1000000000LL);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makePlaneGrid(0.0F), odom.stamp_ns),
        odom,
        filtered_points));

    auto obstacle_odom = odom;
    obstacle_odom.stamp_ns = 1010000000LL;
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({{0.85F, 0.05F, 0.30F}}, obstacle_odom.stamp_ns),
        obstacle_odom,
        filtered_points));

    const auto cell = TerrainMappingTestPeer::cellAt(*node, 0.85, 0.05);
    ASSERT_TRUE(cell.has_value());
    EXPECT_FALSE(cell->obstacle_low_count >= 3U);
    EXPECT_EQ(cell->obstacle_low_count, 1U);
}

TEST_F(TerrainMappingNodeTest, DoesNotClassifyObstacleWithoutGround) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    auto odom = makeOdom(0.0, 0.0, 1000000000LL);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({
            {2.05F, 0.05F, 0.30F},
            {2.05F, 0.05F, 0.31F},
            {2.05F, 0.05F, 0.32F}},
            odom.stamp_ns),
        odom,
        filtered_points));

    EXPECT_EQ(TerrainMappingTestPeer::groundCellCount(*node), 0U);
    EXPECT_EQ(TerrainMappingTestPeer::obstacleCellCount(*node), 0U);
}

TEST_F(TerrainMappingNodeTest, IgnoresPointsAboveRobotCollisionHeight) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    auto odom = makeOdom(0.0, 0.0, 1000000000LL);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makePlaneGrid(0.0F), odom.stamp_ns),
        odom,
        filtered_points));

    auto high_point_odom = odom;
    high_point_odom.stamp_ns = 1010000000LL;
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({
            {0.85F, 0.05F, 1.80F},
            {0.85F, 0.05F, 1.81F},
            {0.85F, 0.05F, 1.82F}},
            high_point_odom.stamp_ns),
        high_point_odom,
        filtered_points));

    EXPECT_EQ(TerrainMappingTestPeer::obstacleCellCount(*node), 0U);
}

TEST_F(TerrainMappingNodeTest, ExpiresStaleObstacleEvidence) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    auto odom = makeOdom(0.0, 0.0, 1000000000LL);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makePlaneGrid(0.0F), odom.stamp_ns),
        odom,
        filtered_points));

    auto obstacle_odom = odom;
    obstacle_odom.stamp_ns = 1010000000LL;
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud({
            {0.85F, 0.05F, 0.30F},
            {0.85F, 0.05F, 0.31F},
            {0.85F, 0.05F, 0.32F}},
            obstacle_odom.stamp_ns),
        obstacle_odom,
        filtered_points));
    ASSERT_EQ(TerrainMappingTestPeer::obstacleCellCount(*node), 1U);

    auto expired_odom = odom;
    expired_odom.stamp_ns = 1700000000LL;
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makePlaneGrid(0.0F), expired_odom.stamp_ns),
        expired_odom,
        filtered_points));

    EXPECT_EQ(TerrainMappingTestPeer::obstacleCellCount(*node), 0U);
    const auto cell = TerrainMappingTestPeer::cellAt(*node, 0.85, 0.05);
    ASSERT_TRUE(cell.has_value());
    EXPECT_EQ(cell->obstacle_low_count, 0U);
    EXPECT_EQ(cell->obstacle_high_count, 0U);
}

TEST_F(TerrainMappingNodeTest, ComputesSimpleTraversabilityCosts) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureTraversability(*node, 10.0, 25.0);

    TerrainCell cell;
    EXPECT_EQ(TerrainMappingTestPeer::traversabilityCost(*node, cell), -1);

    cell.ground_valid = true;
    cell.slope_deg = 0.0F;
    EXPECT_EQ(TerrainMappingTestPeer::traversabilityCost(*node, cell), 0);

    cell.slope_deg = 17.5F;
    EXPECT_EQ(TerrainMappingTestPeer::traversabilityCost(*node, cell), 25);

    cell.slope_deg = 25.0F;
    EXPECT_EQ(TerrainMappingTestPeer::traversabilityCost(*node, cell), 100);

    cell.slope_deg = 0.0F;
    cell.obstacle_low_count = 3U;
    EXPECT_EQ(TerrainMappingTestPeer::traversabilityCost(*node, cell), 100);
}

TEST_F(TerrainMappingNodeTest, ExtractsNearestStableCeilingCandidate) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureCoveredCandidates(*node);

    TerrainCell cell;
    cell.ground_valid = true;
    cell.ground_z = 0.0F;
    cell.ground_normal_x = 0.0F;
    cell.ground_normal_y = 0.0F;
    cell.ground_normal_z = 1.0F;
    cell.z_layer_count = 3U;
    cell.z_layers[0].center_z = 0.0F;
    cell.z_layers[0].point_count = 10U;
    cell.z_layers[1].center_z = 1.0F;
    cell.z_layers[1].min_z = 1.0F;
    cell.z_layers[1].max_z = 1.0F;
    cell.z_layers[1].point_count = 1U;
    cell.z_layers[2].center_z = 2.0F;
    cell.z_layers[2].min_z = 1.55F;
    cell.z_layers[2].max_z = 2.45F;
    cell.z_layers[2].point_count = 3U;

    TerrainMappingTestPeer::updateCeilingCandidate(*node, cell);

    EXPECT_TRUE(cell.ceiling_valid);
    EXPECT_FLOAT_EQ(cell.ceiling_z, 1.55F);
    EXPECT_FLOAT_EQ(cell.clearance, 1.55F);
    // 净空 1.55 落在 [h2+margin, h1+margin)：h1 过不去、h2 能过。
    EXPECT_FALSE(TerrainMappingTestPeer::coveredForForm(
        *node, cell, RobotForm::kH1));
    EXPECT_TRUE(TerrainMappingTestPeer::coveredForForm(
        *node, cell, RobotForm::kH2));
}

TEST_F(TerrainMappingNodeTest, ClassifiesSimpleCoveredMapStates) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureCoveredCandidates(*node);

    TerrainCell cell;
    EXPECT_EQ(TerrainMappingTestPeer::coveredMapValue(*node, cell), -1);
    EXPECT_EQ(TerrainMappingTestPeer::clearanceMapValue(*node, cell), -1);

    cell.ground_valid = true;
    EXPECT_EQ(TerrainMappingTestPeer::coveredMapValue(*node, cell), 0);

    cell.ceiling_valid = true;
    cell.ceiling_z = 2.0F;
    cell.clearance = 2.0F;
    EXPECT_EQ(TerrainMappingTestPeer::coveredMapValue(*node, cell), 50);
    EXPECT_EQ(TerrainMappingTestPeer::clearanceMapValue(*node, cell), 20);

    // covered_map 是 h2 最宽松视角：净空 1.60 对 h1 致命，但 h2 视角是候选。
    cell.clearance = 1.60F;
    EXPECT_EQ(TerrainMappingTestPeer::coveredMapValue(*node, cell), 50);

    // 低于 h2+margin 才是致命。
    cell.clearance = 0.50F;
    EXPECT_EQ(TerrainMappingTestPeer::coveredMapValue(*node, cell), 100);

    cell.clearance = 2.0F;
    cell.obstacle_low_count = 3U;
    EXPECT_EQ(TerrainMappingTestPeer::coveredMapValue(*node, cell), 100);
    EXPECT_EQ(TerrainMappingTestPeer::clearanceMapValue(*node, cell), 100);
}

TEST_F(TerrainMappingNodeTest, BuildsCoveredTunnelEntranceFromSyntheticCloud) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    TerrainMappingTestPeer::configureCoveredCandidates(*node);
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makeTunnelEntranceCloud()),
        odom,
        filtered_points));

    const auto open_ground =
        TerrainMappingTestPeer::coveredMapValueAt(*node, 0.55, 0.05);
    const auto tunnel_floor =
        TerrainMappingTestPeer::coveredMapValueAt(*node, 2.05, 0.05);
    const auto entrance_wall =
        TerrainMappingTestPeer::coveredMapValueAt(*node, 1.05, 1.05);
    const auto unknown =
        TerrainMappingTestPeer::coveredMapValueAt(*node, 5.05, 5.05);
    const auto tunnel_traversability =
        TerrainMappingTestPeer::traversabilityMapValueAt(*node, 2.05, 0.05);
    const auto wall_traversability =
        TerrainMappingTestPeer::traversabilityMapValueAt(*node, 1.05, 1.05);

    ASSERT_TRUE(open_ground.has_value());
    ASSERT_TRUE(tunnel_floor.has_value());
    ASSERT_TRUE(entrance_wall.has_value());
    ASSERT_TRUE(unknown.has_value());
    ASSERT_TRUE(tunnel_traversability.has_value());
    ASSERT_TRUE(wall_traversability.has_value());
    EXPECT_EQ(*open_ground, 0);
    EXPECT_EQ(*tunnel_floor, 50);
    EXPECT_EQ(*entrance_wall, 100);
    EXPECT_EQ(*unknown, -1);
    EXPECT_EQ(*tunnel_traversability, 0);
    EXPECT_EQ(*wall_traversability, 100);
}

TEST_F(TerrainMappingNodeTest, UsesLowestPointOfThickCeilingFromSyntheticCloud) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    TerrainMappingTestPeer::configureCoveredCandidates(*node, 2U, 0.50);
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makeTunnelEntranceCloud(true)),
        odom,
        filtered_points));

    const auto tunnel_floor =
        TerrainMappingTestPeer::cellAt(*node, 2.05, 0.05);
    const auto tunnel_map =
        TerrainMappingTestPeer::coveredMapValueAt(*node, 2.05, 0.05);
    ASSERT_TRUE(tunnel_floor.has_value());
    ASSERT_TRUE(tunnel_map.has_value());

    const TerrainZLayer *thick_layer = nullptr;
    for (std::size_t index = 0U;
         index < tunnel_floor->z_layer_count;
         ++index) {

        if (std::abs(tunnel_floor->z_layers[index].min_z - 1.70F) < 1e-6F) {

            thick_layer = &tunnel_floor->z_layers[index];
            break;
        }
    }
    ASSERT_NE(thick_layer, nullptr);
    EXPECT_NEAR(thick_layer->center_z, 1.90F, 1e-6F);
    EXPECT_NEAR(thick_layer->min_z, 1.70F, 1e-6F);

    EXPECT_TRUE(tunnel_floor->ceiling_valid);
    EXPECT_NEAR(tunnel_floor->ceiling_z, 1.70F, 1e-6F);
    EXPECT_NEAR(tunnel_floor->clearance, 1.70F, 1e-6F);
    EXPECT_TRUE(TerrainMappingTestPeer::coveredForForm(
        *node, *tunnel_floor, RobotForm::kH1));
    EXPECT_EQ(*tunnel_map, 50);
}

TEST_F(TerrainMappingNodeTest, NavCostKeepsCoveredInteriorFreeAndBlocksLowClearance) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureTraversability(*node, 10.0, 25.0);
    TerrainMappingTestPeer::configureCoveredCandidates(*node);

    TerrainCell cell;
    EXPECT_EQ(TerrainMappingTestPeer::navCost(*node, cell), -1);

    cell.ground_valid = true;
    cell.slope_deg = 0.0F;
    EXPECT_EQ(TerrainMappingTestPeer::navCost(*node, cell), 0);

    cell.slope_deg = 17.5F;
    EXPECT_EQ(TerrainMappingTestPeer::navCost(*node, cell), 25);

    // 净空 2.0：两种形态都可过的覆盖格，不加额外代价。
    cell.slope_deg = 0.0F;
    cell.ceiling_valid = true;
    cell.clearance = 2.0F;
    EXPECT_EQ(TerrainMappingTestPeer::navCost(*node, cell), 0);
    EXPECT_EQ(TerrainMappingTestPeer::navCostPermissive(*node, cell), 0);

    // 净空 1.40 落在 [h2+margin, h1+margin)：h1 致命、h2 放行。
    cell.clearance = 1.40F;
    EXPECT_EQ(TerrainMappingTestPeer::navCost(*node, cell), 100);
    EXPECT_EQ(TerrainMappingTestPeer::navCostPermissive(*node, cell), 0);
    EXPECT_EQ(TerrainMappingTestPeer::traversabilityCost(*node, cell), 0);
}

TEST_F(TerrainMappingNodeTest, ExtractsTunnelPortalAndKeepoutFromSyntheticCloud) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    TerrainMappingTestPeer::configureCoveredCandidates(*node);
    TerrainMappingTestPeer::configureNavFeatures(*node, 0.50, 1U);
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makeTunnelEntranceCloud()),
        odom,
        filtered_points));
    TerrainMappingTestPeer::extractCoveredFeatures(*node);

    const auto tunnel_nav =
        TerrainMappingTestPeer::navCostAt(*node, 2.05, 0.05);
    const auto wall_nav =
        TerrainMappingTestPeer::navCostAt(*node, 1.05, 1.05);
    const auto open_keepout =
        TerrainMappingTestPeer::keepoutValueAt(*node, 0.55, 0.05);
    const auto tunnel_keepout =
        TerrainMappingTestPeer::keepoutValueAt(*node, 2.05, 0.05);
    ASSERT_TRUE(tunnel_nav.has_value());
    ASSERT_TRUE(wall_nav.has_value());
    ASSERT_TRUE(open_keepout.has_value());
    ASSERT_TRUE(tunnel_keepout.has_value());
    EXPECT_EQ(*tunnel_nav, 0);
    EXPECT_EQ(*wall_nav, 100);
    EXPECT_EQ(*open_keepout, 0);
    EXPECT_EQ(*tunnel_keepout, 100);

    EXPECT_EQ(TerrainMappingTestPeer::extractedRegionCount(*node), 1U);
    EXPECT_GE(TerrainMappingTestPeer::extractedPortalCount(*node), 1U);
    const auto portal = TerrainMappingTestPeer::portalNear(
        *node,
        1.05,
        0.05,
        0.60);
    ASSERT_TRUE(portal.has_value());
    EXPECT_GT(portal->width, 0.49);
    EXPECT_NEAR(portal->yaw, 0.0, 0.60);

    const auto first_id = portal->id;
    TerrainMappingTestPeer::extractCoveredFeatures(*node);
    const auto tracked = TerrainMappingTestPeer::portalNear(
        *node,
        1.05,
        0.05,
        0.60);
    ASSERT_TRUE(tracked.has_value());
    EXPECT_EQ(tracked->id, first_id);
}

// 净空 1.2 m 的洞：h1 视角致命、h2 视角放行；形态切换后局部代价立即翻转，
// permissive 视角（全局规划用）在 h1 形态下就已经放行。
TEST_F(TerrainMappingNodeTest, DualFormFlipsNavCostForH2OnlyTunnel) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    TerrainMappingTestPeer::configureCoveredCandidates(*node);
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makeTunnelWithCeilingCloud(1.20F)),
        odom,
        filtered_points));

    const auto nav_h1 = TerrainMappingTestPeer::navCostAt(*node, 2.05, 0.05);
    const auto nav_permissive =
        TerrainMappingTestPeer::navCostPermissiveAt(*node, 2.05, 0.05);
    ASSERT_TRUE(nav_h1.has_value());
    ASSERT_TRUE(nav_permissive.has_value());
    EXPECT_EQ(*nav_h1, 100);
    EXPECT_EQ(*nav_permissive, 0);

    TerrainMappingTestPeer::setForm(*node, RobotForm::kH2);
    const auto nav_h2 = TerrainMappingTestPeer::navCostAt(*node, 2.05, 0.05);
    ASSERT_TRUE(nav_h2.has_value());
    EXPECT_EQ(*nav_h2, 0);

    // h2-only 洞口在 h1 形态下也必须出特征，过洞监视才有目标可跟踪。
    TerrainMappingTestPeer::setForm(*node, RobotForm::kH1);
    TerrainMappingTestPeer::extractCoveredFeatures(*node);
    EXPECT_GE(TerrainMappingTestPeer::extractedRegionCount(*node), 1U);
    EXPECT_GE(TerrainMappingTestPeer::extractedPortalCount(*node), 1U);
}

// 净空 0.5 m 低于 h2+margin：任何形态都致命，无区域无洞口。
TEST_F(TerrainMappingNodeTest, TunnelBelowH2IsLethalWithoutPortals) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    TerrainMappingTestPeer::configureCoveredCandidates(*node);
    TerrainMappingTestPeer::configureNavFeatures(*node, 0.50, 1U);
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makeTunnelWithCeilingCloud(0.50F)),
        odom,
        filtered_points));
    TerrainMappingTestPeer::extractCoveredFeatures(*node);

    const auto nav_h1 = TerrainMappingTestPeer::navCostAt(*node, 2.05, 0.05);
    ASSERT_TRUE(nav_h1.has_value());
    EXPECT_EQ(*nav_h1, 100);
    TerrainMappingTestPeer::setForm(*node, RobotForm::kH2);
    const auto nav_h2 = TerrainMappingTestPeer::navCostAt(*node, 2.05, 0.05);
    ASSERT_TRUE(nav_h2.has_value());
    EXPECT_EQ(*nav_h2, 100);
    EXPECT_EQ(TerrainMappingTestPeer::extractedRegionCount(*node), 0U);
    EXPECT_EQ(TerrainMappingTestPeer::extractedPortalCount(*node), 0U);
}

// 高净空（>= h1+margin）的小面积薄梁维持面积过滤，不出特征。
TEST_F(TerrainMappingNodeTest, TallThinBeamWithoutFormSwitchIsDiscarded) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    TerrainMappingTestPeer::configureCoveredCandidates(*node);
    TerrainMappingTestPeer::configureNavFeatures(*node, 0.50, 1U);
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    // 净空 2.0 m 的薄梁：h1 就能过，面积不足按碎斑丢弃。
    std::vector<TerrainPoint> points;
    for (int y_index = -12; y_index <= 12; ++y_index) {

        for (int x_index = -10; x_index <= 12; ++x_index) {

            const float x = 0.05F + 0.10F * static_cast<float>(x_index);
            const float y = 0.05F + 0.10F * static_cast<float>(y_index);
            points.push_back({x, y, 0.0F});
            const bool beam_top = std::abs(y) <= 0.45F &&
                (std::abs(x - 1.05F) < 0.01F ||
                    std::abs(x - 1.15F) < 0.01F);
            if (beam_top) {

                points.push_back({x, y, 2.00F});
                points.push_back({x, y, 2.02F});
            }
        }
    }
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node, makeCloud(points), odom, filtered_points));
    TerrainMappingTestPeer::extractCoveredFeatures(*node);

    EXPECT_EQ(TerrainMappingTestPeer::extractedRegionCount(*node), 0U);
    EXPECT_EQ(TerrainMappingTestPeer::extractedPortalCount(*node), 0U);
}

// h2-only 薄门槛：面积不足但被迫切形态，豁免最小面积，出区域和洞口。
TEST_F(TerrainMappingNodeTest, H2OnlyThinThresholdExemptedFromAreaFilter) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    TerrainMappingTestPeer::configureCoveredCandidates(*node);
    TerrainMappingTestPeer::configureNavFeatures(*node, 0.50, 1U);
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makeThinThresholdCloud()),
        odom,
        filtered_points));
    TerrainMappingTestPeer::extractCoveredFeatures(*node);

    ASSERT_EQ(TerrainMappingTestPeer::extractedRegionCount(*node), 1U);
    EXPECT_GE(TerrainMappingTestPeer::extractedPortalCount(*node), 1U);
    const auto regions = TerrainMappingTestPeer::extractedRegions(*node);
    ASSERT_FALSE(regions.empty());
    // h1 过不去 -> min_clearance 落在 [h2+margin, h1+margin)。
    EXPECT_GE(regions[0].min_clearance, 0.89F);
    EXPECT_LT(regions[0].min_clearance, 1.60F);

    // 两种形态下的代价行为：h1 挡、h2 放。
    const auto nav_h1 = TerrainMappingTestPeer::navCostAt(*node, 1.05, 0.05);
    const auto nav_permissive =
        TerrainMappingTestPeer::navCostPermissiveAt(*node, 1.05, 0.05);
    ASSERT_TRUE(nav_h1.has_value());
    ASSERT_TRUE(nav_permissive.has_value());
    EXPECT_EQ(*nav_h1, 100);
    EXPECT_EQ(*nav_permissive, 0);
}

// 毒化扩散：低洞致命格扩散到无顶部观测的邻近格，k=0 关闭。
TEST_F(TerrainMappingNodeTest, LethalDilationPoisonsUnobservedCeilingGaps) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    TerrainMappingTestPeer::configureCoveredCandidates(*node);
    auto odom = makeOdom(0.0, 0.0);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makeTunnelWithCeilingCloud(0.50F)),
        odom,
        filtered_points));

    // 洞口外的开放地面格（x=0.95）紧邻低洞致命格，被毒化。
    const auto poisoned = TerrainMappingTestPeer::navCostAt(*node, 0.95, 0.05);
    ASSERT_TRUE(poisoned.has_value());
    EXPECT_EQ(*poisoned, 100);

    // 关闭毒化后，同一格按开放地面放行。
    TerrainMappingTestPeer::setLethalDilation(*node, 0U);
    TerrainMappingTestPeer::updateLethalDilation(*node);
    const auto unpoisoned =
        TerrainMappingTestPeer::navCostAt(*node, 0.95, 0.05);
    ASSERT_TRUE(unpoisoned.has_value());
    EXPECT_EQ(*unpoisoned, 0);
}

// 特征消息字段：区域 min_clearance 与 robot_inside。
TEST_F(TerrainMappingNodeTest, RegionReportsMinClearanceAndRobotInside) {

    auto node = std::make_shared<TerrainMappingNode>();
    TerrainMappingTestPeer::configureGroundSupport(*node);
    TerrainMappingTestPeer::configureObstacleExtraction(*node);
    TerrainMappingTestPeer::configureCoveredCandidates(*node);
    TerrainMappingTestPeer::configureNavFeatures(*node, 0.50, 1U);
    // odom 取 (2.0, 0.0)：若取 (2.05, 0.05)，栅格原点会让所有云点恰好
    // 压在格边界上，浮点误差把点散射进相邻格，地图出现伪空洞。
    auto odom = makeOdom(2.00, 0.00);
    odom.position_z = 0.30;
    std::vector<TerrainPoint> filtered_points;

    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makeTunnelEntranceCloud()),
        odom,
        filtered_points));
    TerrainMappingTestPeer::extractCoveredFeatures(*node);

    ASSERT_EQ(TerrainMappingTestPeer::extractedRegionCount(*node), 1U);
    auto regions = TerrainMappingTestPeer::extractedRegions(*node);
    ASSERT_FALSE(regions.empty());
    EXPECT_NEAR(regions[0].min_clearance, 2.0F, 0.05F);
    EXPECT_TRUE(regions[0].robot_inside);

    // 车在洞外时 robot_inside 为 false。
    auto outside_odom = makeOdom(0.0, 0.0, 1200000000LL);
    outside_odom.position_z = 0.30;
    ASSERT_TRUE(TerrainMappingTestPeer::processCloud(
        *node,
        makeCloud(makeTunnelEntranceCloud(), 1200000000LL),
        outside_odom,
        filtered_points));
    TerrainMappingTestPeer::extractCoveredFeatures(*node);
    regions = TerrainMappingTestPeer::extractedRegions(*node);
    ASSERT_FALSE(regions.empty());
    EXPECT_FALSE(regions[0].robot_inside);
}

}  // namespace small_point_lio_map_tools
