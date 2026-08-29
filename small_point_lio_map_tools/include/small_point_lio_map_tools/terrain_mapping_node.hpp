#ifndef SMALL_POINT_LIO_MAP_TOOLS__TERRAIN_MAPPING_NODE_HPP_
#define SMALL_POINT_LIO_MAP_TOOLS__TERRAIN_MAPPING_NODE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include "std_msgs/msg/u_int8.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/subscription.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "small_point_lio_interfaces/msg/terrain_features.hpp"
#include "std_msgs/msg/header.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace small_point_lio_map_tools {

class TerrainMappingTestPeer;

// 机器人形态。h1 是高形态（默认行进形态），h2 是低形态（过洞形态）。
// 数值与 /robot_form 话题的字段值保持一致（1=h1，2=h2）。
enum class RobotForm : std::uint8_t {
    kH1 = 1U,
    kH2 = 2U,
};

// 与点云时间对应的轻量里程计样本。
struct OdomSample {
    std::int64_t stamp_ns{0};
    double position_x{0.0};
    double position_y{0.0};
    double position_z{0.0};
    double orientation_x{0.0};
    double orientation_y{0.0};
    double orientation_z{0.0};
    double orientation_w{1.0};
};

constexpr std::size_t kTerrainMaxZLayers = 4U;

struct TerrainZLayer {
    float center_z{0.0F};
    std::uint32_t point_count{0U};
    float min_z{std::numeric_limits<float>::infinity()};
    float max_z{-std::numeric_limits<float>::infinity()};
};

// 保存高度统计、地面拟合和短期障碍证据。
struct TerrainCell {
    bool observed{false};
    bool support_valid{false}; // 可以被其他 cell 通过连续 z 传播过来
    bool support_seed{false}; // 作为种子传播
    std::uint32_t point_count{0U};
    float min_z{std::numeric_limits<float>::infinity()};
    float max_z{-std::numeric_limits<float>::infinity()};
    double z_sum{0.0};
    std::array<TerrainZLayer, kTerrainMaxZLayers> z_layers{};
    std::size_t z_layer_count{0U};
    float support_z{std::numeric_limits<float>::quiet_NaN()}; // 有效候选z
    std::int64_t support_update_stamp_ns{-1}; // 最近一次传播确认时间
    bool ground_valid{false};
    float ground_z{std::numeric_limits<float>::quiet_NaN()}; // 地面高度
    // 地面法向量
    float ground_normal_x{std::numeric_limits<float>::quiet_NaN()};
    float ground_normal_y{std::numeric_limits<float>::quiet_NaN()};
    float ground_normal_z{std::numeric_limits<float>::quiet_NaN()};
    // 地面坡度角度
    float slope_deg{std::numeric_limits<float>::quiet_NaN()};
    float plane_residual{std::numeric_limits<float>::quiet_NaN()};
    // 只是由邻域格数和拟合残差构成的质量分数，不是概率。
    float ground_confidence{0.0F};
    // 同一栅格内近期高于局部地面的障碍命中。
    // 障碍证据按形态分带累计：低带 (min_obstacle_height, h2]，高带 (h2, h1]。
    // 低带命中对两种形态都是碰撞；高带命中只有 h1 形态会撞（h2 可从下方通过）。
    // 有效性按需派生，见 obstacleValidForForm()。
    std::uint32_t obstacle_low_count{0U};
    std::uint32_t obstacle_high_count{0U};
    float obstacle_max_height{std::numeric_limits<float>::quiet_NaN()};
    float obstacle_max_z{std::numeric_limits<float>::quiet_NaN()};
    std::int64_t obstacle_update_stamp_ns{-1};
    // 地面上方最近的稳定占用层；当前只表示覆盖结构候选。
    bool ceiling_valid{false};
    float ceiling_z{std::numeric_limits<float>::quiet_NaN()};
    float clearance{std::numeric_limits<float>::quiet_NaN()};
    // 毒化扩散：邻域内存在「净空不足（h2 也过不去）」的覆盖格，而本格
    // 没有观测到顶部。假开放的观测缝隙按致命处理，两种形态都不放行。
    bool lethal_poisoned{false};
};

struct TerrainPoint {
    float x{0.0F};
    float y{0.0F};
    float z{0.0F};
};

class TerrainMappingNode final : public rclcpp::Node {
public:
    TerrainMappingNode();

private:
    friend class TerrainMappingTestPeer;
    using CloudMsg = sensor_msgs::msg::PointCloud2;
    using OdomMsg = nav_msgs::msg::Odometry;

    struct PendingCloud {
        std::int64_t stamp_ns{0};
        CloudMsg::ConstSharedPtr msg;
    };

    struct MatchedInput {
        CloudMsg::ConstSharedPtr cloud;
        OdomSample odom;
    };

    // 启动阶段的 hint 参考平面或拟合成功后的真实地面平面。
    struct InitialGroundPlane {
        TerrainPoint centroid;
        TerrainPoint normal;
        TerrainPoint anchor;
        double residual{0.0};
        double base_height{0.0};
        std::size_t sample_count{0U};
        std::int64_t stamp_ns{-1};
    };

    struct TrackedFeature {
        std::uint32_t id{0U};
        double x{0.0};
        double y{0.0};
    };

    struct ExtractedCoveredRegion {
        std::uint32_t id{0U};
        double x{0.0};
        double y{0.0};
        double z{0.0};
        double area{0.0};
        // 区域内最小净空（几何量，与形态无关）。行为树/过洞监视节点
        // 用它对照 h1/h2 判断是否需要切换形态。
        float min_clearance{0.0F};
        // 提取时刻车体所在格是否属于本区域。
        bool robot_inside{false};
        std::vector<std::uint32_t> portal_ids;
        std::vector<std::size_t> cells;
    };

    struct ExtractedPortal {
        std::uint32_t id{0U};
        std::uint32_t region_id{0U};
        double x{0.0};
        double y{0.0};
        double z{0.0};
        double yaw{0.0};
        double width{0.0};
        float confidence{0.0F};
    };

    void loadParams();

    // ==================== 输入订阅回调和时间同步 ====================
    void onCloud(const CloudMsg::ConstSharedPtr msg);
    void onOdom(const OdomMsg::ConstSharedPtr msg);
    void onForm(const std_msgs::msg::UInt8::ConstSharedPtr msg);
    // 形态切换后立即重发随形态变化的地图，不等下一个更新周期。
    void publishFormDependentMaps();
    void tryMatchPendingClouds();
    void processMatchedCloud(const MatchedInput &matched_input);
    bool findNearestOdomLocked(
        std::int64_t cloud_stamp_ns,
        OdomSample &matched_odom) const;
    void trimOdomBufferLocked();
    std::int64_t stampToNanoseconds(const rclcpp::Time &stamp) const;

    // ==================== 局部滚动 XY 栅格和点云插入 ====================
    bool processSynchronizedCloud(
        const CloudMsg &cloud,
        const OdomSample &matched_odom,
        std::vector<TerrainPoint> &filtered_points,
        bool *ground_support_updated = nullptr);
    void initializeTerrainGridLocked(double center_x, double center_y);
    void resetTerrainGrid();
    void recenterTerrainGridLocked(double robot_x, double robot_y);
    bool worldToGridLocked(
        double x,
        double y,
        std::size_t &cell_index) const;
    void insertTerrainPointLocked(const TerrainPoint &point);

    // ==================== 地面初始化（启动拟合） ====================
    void updateZLayersLocked(TerrainCell &cell, float z);
    bool computeBaseZAxis(
        const OdomSample &odom,
        TerrainPoint &base_z_axis) const;
    bool fitInitialGroundPlaneLocked(
        const OdomSample &odom,
        InitialGroundPlane &plane,
        std::size_t &candidate_count) const;
    bool updateGroundInitializationLocked(const OdomSample &odom);
    bool computeExpectedGroundPoint(
        const OdomSample &odom,
        TerrainPoint &expected_ground) const;

    // ==================== 地面支撑传播与地面拟合 ====================
    void resetGroundInitializationLocked();
    void updateGroundSupportLocked(
        const OdomSample &odom,
        std::size_t &seed_count,
        std::size_t &support_count,
        TerrainPoint &expected_ground);
    std::size_t updateGroundFitsLocked();
    bool fitGroundPlaneAtCellLocked(std::size_t cell_index);
    bool selectLayerNearHeight(
        const TerrainCell &cell,
        float reference_z,
        float max_height_difference,
        float &selected_z) const;

    // ==================== 障碍物证据 ====================
    bool computeRelativeGroundHeightLocked(
        const TerrainPoint &point,
        float &relative_height) const;
    void updateObstacleEvidenceLocked(
        const TerrainPoint &point,
        std::int64_t stamp_ns);
    void expireObstacleEvidenceLocked(std::int64_t stamp_ns);

    // ==================== 顶部覆盖层与可通行性 ====================
    void updateCeilingCandidate(TerrainCell &cell) const;
    void updateCeilingCandidatesLocked();
    // 低带障碍命中（h2 可撞）与带组合（h1 额外可撞）按形态派生有效性。
    bool obstacleValidForForm(const TerrainCell &cell, RobotForm form) const;
    bool coveredTraversableForForm(const TerrainCell &cell, RobotForm form) const;
    double formCollisionHeight(RobotForm form) const;
    std::int8_t computeTraversabilityCost(
        const TerrainCell &cell,
        RobotForm form) const;
    std::int8_t computeClearanceMapValue(const TerrainCell &cell) const;
    std::int8_t computeCoveredMapValue(const TerrainCell &cell) const;
    // 当前形态视角（局部规划）与 h2 最宽松视角（全局规划）。
    std::int8_t computeNavCost(const TerrainCell &cell) const;
    std::int8_t computeNavCost(const TerrainCell &cell, RobotForm form) const;
    std::int8_t computeNavCostPermissive(const TerrainCell &cell) const;
    // 致命覆盖格向无顶部观测格的毒化扩散，见 lethal_poisoned 注释。
    void updateLethalDilationLocked();

    // ==================== 覆盖区域、洞口与 keepout ====================
    bool indexToGridLocked(
        std::size_t index,
        std::size_t &grid_x,
        std::size_t &grid_y) const;
    bool offsetIndexLocked(
        std::size_t index,
        int dx,
        int dy,
        std::size_t &neighbor_index) const;
    void cellCenterLocked(
        std::size_t index,
        double &x,
        double &y) const;
    bool isOpenGroundCell(const TerrainCell &cell) const;
    std::uint32_t matchOrAllocateFeatureId(
        double x,
        double y,
        const std::vector<TrackedFeature> &previous,
        std::vector<char> &used);
    void resetCoveredFeatureTrackingLocked();
    void updateCoveredFeaturesLocked();
    void fillCoveredKeepoutLocked(std::vector<std::int8_t> &data) const;
    void initializeOccupancyGridLocked(
        nav_msgs::msg::OccupancyGrid &grid,
        const std_msgs::msg::Header &source_header) const;
    // 填充一张与滚动栅格同形状的逐格值地图；栅格未初始化时返回 false。
    bool fillTerrainGridLocked(
        nav_msgs::msg::OccupancyGrid &grid,
        const std_msgs::msg::Header &source_header,
        const std::function<std::int8_t(const TerrainCell &)> &value_at) const;
    void publishTerrainFeatures(const CloudMsg &source_cloud);
    void publishFeatureMarkers(const CloudMsg &source_cloud);

    // ==================== 调试输出发布 ====================
    void publishDebugOutputs(
        const CloudMsg &source_cloud,
        const std::vector<TerrainPoint> &filtered_points,
        bool publish_maps);
    void publishInitialGroundPlane(const CloudMsg &source_cloud);

    // ==================== 订阅/发布句柄 ====================
    rclcpp::Subscription<CloudMsg>::SharedPtr cloud_sub_;
    rclcpp::Subscription<OdomMsg>::SharedPtr odom_sub_;
    rclcpp::Publisher<CloudMsg>::SharedPtr filtered_cloud_publisher_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
        observed_map_publisher_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
        ground_candidate_map_publisher_;
    rclcpp::Publisher<CloudMsg>::SharedPtr ground_cloud_publisher_;
    rclcpp::Publisher<CloudMsg>::SharedPtr initial_ground_plane_publisher_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
        slope_map_publisher_;
    rclcpp::Publisher<CloudMsg>::SharedPtr obstacle_cloud_publisher_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
        obstacle_map_publisher_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
        traversability_map_publisher_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
        clearance_map_publisher_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
        covered_map_publisher_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
        nav_cost_map_publisher_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
        nav_cost_permissive_map_publisher_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
        covered_keepout_publisher_;
    rclcpp::Publisher<small_point_lio_interfaces::msg::TerrainFeatures>::
        SharedPtr features_publisher_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        feature_marker_publisher_;

    // ==================== 形态订阅 ====================
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr form_sub_;

    // ==================== 时间同步缓存 ====================
    mutable std::mutex sync_mutex_;
    std::deque<OdomSample> odom_buffer_;
    std::deque<PendingCloud> pending_clouds_;

    // ==================== 地形栅格状态 ====================
    mutable std::mutex terrain_mutex_;
    std::vector<TerrainCell> terrain_grid_;
    std::size_t terrain_grid_width_cells_{0U};
    std::size_t terrain_grid_height_cells_{0U};
    double terrain_origin_x_{0.0};
    double terrain_origin_y_{0.0};
    bool terrain_grid_initialized_{false};

    // ==================== 时间同步参数 ====================
    std::size_t max_odom_buffer_size_{200};
    std::size_t max_pending_cloud_size_{20};
    std::int64_t max_sync_delay_ns_{50000000LL};

    // ==================== 栅格与点云过滤参数 ====================
    double resolution_{0.10};
    double map_width_{20.0};
    double map_height_{20.0};
    double recenter_distance_{2.0};
    double self_filter_radius_{0.30};
    double min_point_range_{0.30};
    double z_layer_merge_threshold_{0.10};

    // ==================== 地面初始化参数 ====================
    double ground_height_hint_{0.30};
    double ground_height_search_half_range_{0.40};
    double ground_init_fit_radius_{2.50};
    double ground_init_duration_sec_{2.0};
    double base_to_ground_height_{0.0};

    // ==================== 地面支撑传播参数 ====================
    double seed_radius_{0.80};
    double seed_height_tolerance_{0.15};
    std::size_t seed_min_cells_{3U};
    std::size_t ground_layer_min_points_{2U};
    double propagation_max_slope_deg_{25.0};
    double propagation_height_tolerance_{0.02};
    double max_ground_step_{0.10};
    double ground_update_rate_hz_{10.0};
    double ground_support_hold_time_sec_{0.50};
    double pca_radius_{0.30};
    std::size_t pca_min_cells_{8U};
    double max_plane_residual_{0.05};

    // ==================== 障碍物检测参数 ====================
    double min_obstacle_height_{0.08};
    double obstacle_ground_search_radius_{0.30};
    std::size_t min_obstacle_points_{3U};
    double obstacle_hold_time_sec_{0.50};

    // ==================== 顶部覆盖层与可通行性参数 ====================
    std::size_t ceiling_min_points_{2U};
    double clearance_margin_{0.10};
    double clearance_visualization_max_height_{2.50};
    double slope_visualization_max_deg_{25.0};
    double preferred_slope_deg_{10.0};
    double lethal_slope_deg_{25.0};
    // 双形态整车碰撞高度。h1 为默认行进形态，h2 为过洞低形态；
    // 多数隧洞净空预期落在 [h2, h1) 区间，只在 h2 形态放行。
    double robot_height_h1_{1.50};
    double robot_height_h2_{0.80};
    RobotForm robot_form_{RobotForm::kH1};
    // 「净空不足」覆盖格向无顶部观测格的毒化扩散半径（格数），0 关闭。
    std::size_t covered_lethal_dilation_cells_{1U};
    double robot_footprint_width_{0.50};
    double min_covered_region_area_{0.0};
    double feature_track_distance_{1.50};
    std::size_t covered_keepout_inflation_cells_{1U};
    bool covered_keepout_enable_{true};

    // ==================== 内部状态 ====================
    std::int64_t ground_update_period_ns_{100000000LL};
    std::int64_t ground_support_hold_time_ns_{500000000LL};
    std::int64_t obstacle_hold_time_ns_{500000000LL};
    std::int64_t last_ground_update_stamp_ns_{-1};
    std::int64_t ground_initialization_start_stamp_ns_{-1};
    bool ground_height_initialized_{false};
    bool initial_ground_plane_valid_{false};
    InitialGroundPlane initial_ground_plane_;
    std::vector<ExtractedCoveredRegion> extracted_regions_;
    std::vector<ExtractedPortal> extracted_portals_;
    std::vector<TrackedFeature> tracked_regions_;
    std::vector<TrackedFeature> tracked_portals_;
    std::uint32_t next_feature_id_{1U};
    // 最近一次地图发布时的车体位置与栅格 header，供形态切换后即时重发布。
    double last_robot_x_{0.0};
    double last_robot_y_{0.0};
    std_msgs::msg::Header last_map_header_;
    bool last_map_header_valid_{false};

    // ==================== 发布开关 ====================
    bool publish_filtered_cloud_{true};
    bool publish_observed_map_{true};
    bool publish_ground_candidate_map_{true};
    bool publish_ground_cloud_{true};
    bool publish_initial_ground_plane_{true};
    bool publish_slope_map_{true};
    bool publish_obstacle_cloud_{true};
    bool publish_obstacle_map_{true};
    bool publish_traversability_map_{true};
    bool publish_clearance_map_{true};
    bool publish_covered_map_{true};
    bool publish_nav_cost_map_{true};
    bool publish_nav_cost_permissive_map_{true};
    bool publish_covered_keepout_{true};
    bool publish_terrain_features_{true};
    bool publish_feature_markers_{true};

    // ==================== 主题与坐标系配置 ====================
    std::string cloud_topic_{"/cloud_registered"};
    std::string odom_topic_{"/Odometry"};
    std::string odom_frame_{"odom"};
    std::string base_frame_{"base_link"};
};
}  // namespace small_point_lio_map_tools

#endif  // SMALL_POINT_LIO_MAP_TOOLS__TERRAIN_MAPPING_NODE_HPP_
