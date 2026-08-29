#include "small_point_lio_map_tools/terrain_mapping_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <mutex>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include "geometry_msgs/msg/quaternion.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace small_point_lio_map_tools {

TerrainMappingNode::TerrainMappingNode()
    : rclcpp::Node("terrain_mapping_node") {

    loadParams();

    cloud_sub_ = create_subscription<CloudMsg>(
        cloud_topic_,
        rclcpp::SensorDataQoS(),
        std::bind(&TerrainMappingNode::onCloud, this, std::placeholders::_1));
    odom_sub_ = create_subscription<OdomMsg>(
        odom_topic_,
        rclcpp::SensorDataQoS(),
        std::bind(&TerrainMappingNode::onOdom, this, std::placeholders::_1));

    filtered_cloud_publisher_ =
        create_publisher<CloudMsg>("/terrain/filtered_cloud", 10);
    observed_map_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/terrain/observed_map",
        rclcpp::QoS(1).reliable().transient_local());
    ground_candidate_map_publisher_ =
        create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/terrain/ground_candidate_map",
            rclcpp::QoS(1).reliable().transient_local());
    ground_cloud_publisher_ =
        create_publisher<CloudMsg>("/terrain/ground_cloud", 10);
    initial_ground_plane_publisher_ = create_publisher<CloudMsg>(
        "/terrain/initial_ground_plane",
        rclcpp::QoS(1).reliable().transient_local());
    slope_map_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/terrain/slope_map",
        rclcpp::QoS(1).reliable().transient_local());
    obstacle_cloud_publisher_ =
        create_publisher<CloudMsg>("/terrain/obstacle_cloud", 10);
    obstacle_map_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/terrain/obstacle_map",
        rclcpp::QoS(1).reliable().transient_local());
    traversability_map_publisher_ =
        create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/terrain/traversability_map",
            rclcpp::QoS(1).reliable().transient_local());
    clearance_map_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/terrain/clearance_map",
        rclcpp::QoS(1).reliable().transient_local());
    covered_map_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/terrain/covered_map",
        rclcpp::QoS(1).reliable().transient_local());
    nav_cost_map_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/terrain/nav_cost_map",
        rclcpp::QoS(1).reliable().transient_local());
    nav_cost_permissive_map_publisher_ =
        create_publisher<nav_msgs::msg::OccupancyGrid>(
            "/terrain/nav_cost_map_permissive",
            rclcpp::QoS(1).reliable().transient_local());
    covered_keepout_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/terrain/covered_keepout",
        rclcpp::QoS(1).reliable().transient_local());
    features_publisher_ =
        create_publisher<small_point_lio_interfaces::msg::TerrainFeatures>(
            "/terrain/features",
            10);
    feature_marker_publisher_ =
        create_publisher<visualization_msgs::msg::MarkerArray>(
            "/terrain/feature_markers",
            10);

    // 形态标志由外部（适配节点/行为树/手动）发布；latched 保证晚加入者
    // 拿到当前形态。切换后立即重发随形态变化的代价图。
    form_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/robot_form",
        rclcpp::QoS(1).reliable().transient_local(),
        std::bind(&TerrainMappingNode::onForm, this, std::placeholders::_1));

    RCLCPP_INFO(
        get_logger(),
        "Terrain mapping input: cloud=%s odom=%s frame=%s base=%s",
        cloud_topic_.c_str(),
        odom_topic_.c_str(),
        odom_frame_.c_str(),
        base_frame_.c_str());
    RCLCPP_INFO(
        get_logger(),
        "Terrain grid: resolution=%.3f width=%.1f height=%.1f recenter=%.1f",
        resolution_,
        map_width_,
        map_height_,
        recenter_distance_);
    RCLCPP_INFO(
        get_logger(),
        "Ground initialization: hint=%.3f search=+/-%.2f radius=%.2f "
        "wait=%.1fs",
        ground_height_hint_,
        ground_height_search_half_range_,
        ground_init_fit_radius_,
        ground_init_duration_sec_);
    RCLCPP_INFO(
        get_logger(),
        "Ground support: seed_radius=%.2f "
        "seed_tolerance=%.2f max_slope=%.1f max_step=%.2f "
        "update_rate=%.1fHz hold=%.2fs",
        seed_radius_,
        seed_height_tolerance_,
        propagation_max_slope_deg_,
        max_ground_step_,
        ground_update_rate_hz_,
        ground_support_hold_time_sec_);
    RCLCPP_INFO(
        get_logger(),
        "Ground PCA: radius=%.2f min_cells=%zu max_residual=%.3f",
        pca_radius_,
        pca_min_cells_,
        max_plane_residual_);
    RCLCPP_INFO(
        get_logger(),
        "Obstacle extraction: height=(%.2f, %.2f] min_points=%zu "
        "ground_radius=%.2f hold=%.2fs",
        min_obstacle_height_,
        robot_height_h1_,
        min_obstacle_points_,
        obstacle_ground_search_radius_,
        obstacle_hold_time_sec_);
    RCLCPP_INFO(
        get_logger(),
        "Traversability: preferred_slope=%.1f deg lethal_slope=%.1f deg",
        preferred_slope_deg_,
        lethal_slope_deg_);
    RCLCPP_INFO(
        get_logger(),
        "Robot forms: h1=%.2f m h2=%.2f m active=%s clearance_margin=%.2f "
        "lethal_dilation=%zu",
        robot_height_h1_,
        robot_height_h2_,
        robot_form_ == RobotForm::kH2 ? "h2" : "h1",
        clearance_margin_,
        covered_lethal_dilation_cells_);
    RCLCPP_INFO(
        get_logger(),
        "Covered candidates: ceiling_min_points=%zu h2_clearance=%.2f m "
        "h1_clearance=%.2f m visualization_max=%.2f m",
        ceiling_min_points_,
        robot_height_h2_ + clearance_margin_,
        robot_height_h1_ + clearance_margin_,
        clearance_visualization_max_height_);
    RCLCPP_INFO(
        get_logger(),
        "Nav cost / features: footprint_width=%.2f min_region_area=%.2f "
        "track=%.2f keepout_inflate=%zu keepout_enable=%s",
        robot_footprint_width_,
        min_covered_region_area_ > 0.0
            ? min_covered_region_area_
            : robot_footprint_width_ * robot_footprint_width_,
        feature_track_distance_,
        covered_keepout_inflation_cells_,
        covered_keepout_enable_ ? "true" : "false");
}

void TerrainMappingNode::loadParams() {

    cloud_topic_ = declare_parameter<std::string>("cloud_topic", cloud_topic_);
    odom_topic_ = declare_parameter<std::string>("odom_topic", odom_topic_);
    odom_frame_ = declare_parameter<std::string>("odom_frame", odom_frame_);
    base_frame_ = declare_parameter<std::string>("base_frame", base_frame_);

    const auto buffer_size = declare_parameter<std::int64_t>(
        "max_odom_buffer_size",
        static_cast<std::int64_t>(max_odom_buffer_size_));
    if (buffer_size <= 0) {

        RCLCPP_WARN(
            get_logger(),
            "max_odom_buffer_size must be positive; using 1");
    }
    max_odom_buffer_size_ = buffer_size > 0
        ? static_cast<std::size_t>(buffer_size)
        : 1U;

    const auto pending_cloud_size = declare_parameter<std::int64_t>(
        "max_pending_cloud_size",
        static_cast<std::int64_t>(max_pending_cloud_size_));
    if (pending_cloud_size <= 0) {

        RCLCPP_WARN(
            get_logger(),
            "max_pending_cloud_size must be positive; using 1");
    }
    max_pending_cloud_size_ = pending_cloud_size > 0
        ? static_cast<std::size_t>(pending_cloud_size)
        : 1U;

    max_sync_delay_ns_ = declare_parameter<std::int64_t>(
        "max_sync_delay_ns",
        max_sync_delay_ns_);
    if (max_sync_delay_ns_ < 0) {

        RCLCPP_WARN(get_logger(), "max_sync_delay_ns must not be negative; using 0");
        max_sync_delay_ns_ = 0;
    }

    resolution_ = declare_parameter<double>("resolution", resolution_);
    map_width_ = declare_parameter<double>("map_width", map_width_);
    map_height_ = declare_parameter<double>("map_height", map_height_);
    recenter_distance_ = declare_parameter<double>(
        "recenter_distance",
        recenter_distance_);
    self_filter_radius_ = declare_parameter<double>(
        "self_filter_radius",
        self_filter_radius_);
    min_point_range_ = declare_parameter<double>(
        "min_point_range",
        min_point_range_);
    z_layer_merge_threshold_ = declare_parameter<double>(
        "z_layer_merge_threshold",
        z_layer_merge_threshold_);
    ground_height_hint_ = declare_parameter<double>(
        "ground_height_hint",
        ground_height_hint_);
    ground_height_search_half_range_ = declare_parameter<double>(
        "ground_height_search_half_range",
        ground_height_search_half_range_);
    ground_init_fit_radius_ = declare_parameter<double>(
        "ground_init_fit_radius",
        ground_init_fit_radius_);
    ground_init_duration_sec_ = declare_parameter<double>(
        "ground_init_duration_sec",
        ground_init_duration_sec_);
    seed_radius_ = declare_parameter<double>("seed_radius", seed_radius_);
    seed_height_tolerance_ = declare_parameter<double>(
        "seed_height_tolerance",
        seed_height_tolerance_);
    const auto seed_min_cells = declare_parameter<std::int64_t>(
        "seed_min_cells",
        static_cast<std::int64_t>(seed_min_cells_));
    const auto ground_layer_min_points = declare_parameter<std::int64_t>(
        "ground_layer_min_points",
        static_cast<std::int64_t>(ground_layer_min_points_));
    propagation_max_slope_deg_ = declare_parameter<double>(
        "propagation_max_slope_deg",
        propagation_max_slope_deg_);
    propagation_height_tolerance_ = declare_parameter<double>(
        "propagation_height_tolerance",
        propagation_height_tolerance_);
    max_ground_step_ = declare_parameter<double>(
        "max_ground_step",
        max_ground_step_);
    ground_update_rate_hz_ = declare_parameter<double>(
        "ground_update_rate_hz",
        ground_update_rate_hz_);
    ground_support_hold_time_sec_ = declare_parameter<double>(
        "ground_support_hold_time_sec",
        ground_support_hold_time_sec_);
    pca_radius_ = declare_parameter<double>("pca_radius", pca_radius_);
    const auto pca_min_cells = declare_parameter<std::int64_t>(
        "pca_min_cells",
        static_cast<std::int64_t>(pca_min_cells_));
    max_plane_residual_ = declare_parameter<double>(
        "max_plane_residual",
        max_plane_residual_);
    min_obstacle_height_ = declare_parameter<double>(
        "min_obstacle_height",
        min_obstacle_height_);
    robot_height_h1_ = declare_parameter<double>(
        "robot_height_h1",
        robot_height_h1_);
    robot_height_h2_ = declare_parameter<double>(
        "robot_height_h2",
        robot_height_h2_);
    const auto robot_form_initial = declare_parameter<std::int64_t>(
        "robot_form_initial",
        robot_form_ == RobotForm::kH2 ? 2 : 1);
    const auto lethal_dilation_cells = declare_parameter<std::int64_t>(
        "covered_lethal_dilation_cells",
        static_cast<std::int64_t>(covered_lethal_dilation_cells_));
    obstacle_ground_search_radius_ = declare_parameter<double>(
        "obstacle_ground_search_radius",
        obstacle_ground_search_radius_);
    const auto min_obstacle_points = declare_parameter<std::int64_t>(
        "min_obstacle_points",
        static_cast<std::int64_t>(min_obstacle_points_));
    obstacle_hold_time_sec_ = declare_parameter<double>(
        "obstacle_hold_time_sec",
        obstacle_hold_time_sec_);
    const auto ceiling_min_points = declare_parameter<std::int64_t>(
        "ceiling_min_points",
        static_cast<std::int64_t>(ceiling_min_points_));
    clearance_margin_ = declare_parameter<double>(
        "clearance_margin",
        clearance_margin_);
    clearance_visualization_max_height_ = declare_parameter<double>(
        "clearance_visualization_max_height",
        clearance_visualization_max_height_);
    slope_visualization_max_deg_ = declare_parameter<double>(
        "slope_visualization_max_deg",
        slope_visualization_max_deg_);
    preferred_slope_deg_ = declare_parameter<double>(
        "preferred_slope_deg",
        preferred_slope_deg_);
    lethal_slope_deg_ = declare_parameter<double>(
        "lethal_slope_deg",
        lethal_slope_deg_);
    robot_footprint_width_ = declare_parameter<double>(
        "robot_footprint_width",
        robot_footprint_width_);
    min_covered_region_area_ = declare_parameter<double>(
        "min_covered_region_area",
        min_covered_region_area_);
    feature_track_distance_ = declare_parameter<double>(
        "feature_track_distance",
        feature_track_distance_);
    const auto keepout_inflation_cells = declare_parameter<std::int64_t>(
        "covered_keepout_inflation_cells",
        static_cast<std::int64_t>(covered_keepout_inflation_cells_));
    covered_keepout_enable_ = declare_parameter<bool>(
        "covered_keepout_enable",
        covered_keepout_enable_);
    publish_filtered_cloud_ = declare_parameter<bool>(
        "publish_filtered_cloud",
        publish_filtered_cloud_);
    publish_observed_map_ = declare_parameter<bool>(
        "publish_observed_map",
        publish_observed_map_);
    publish_ground_candidate_map_ = declare_parameter<bool>(
        "publish_ground_candidate_map",
        publish_ground_candidate_map_);
    publish_ground_cloud_ = declare_parameter<bool>(
        "publish_ground_cloud",
        publish_ground_cloud_);
    publish_initial_ground_plane_ = declare_parameter<bool>(
        "publish_initial_ground_plane",
        publish_initial_ground_plane_);
    publish_slope_map_ = declare_parameter<bool>(
        "publish_slope_map",
        publish_slope_map_);
    publish_obstacle_cloud_ = declare_parameter<bool>(
        "publish_obstacle_cloud",
        publish_obstacle_cloud_);
    publish_obstacle_map_ = declare_parameter<bool>(
        "publish_obstacle_map",
        publish_obstacle_map_);
    publish_traversability_map_ = declare_parameter<bool>(
        "publish_traversability_map",
        publish_traversability_map_);
    publish_clearance_map_ = declare_parameter<bool>(
        "publish_clearance_map",
        publish_clearance_map_);
    publish_covered_map_ = declare_parameter<bool>(
        "publish_covered_map",
        publish_covered_map_);
    publish_nav_cost_map_ = declare_parameter<bool>(
        "publish_nav_cost_map",
        publish_nav_cost_map_);
    publish_nav_cost_permissive_map_ = declare_parameter<bool>(
        "publish_nav_cost_permissive_map",
        publish_nav_cost_permissive_map_);
    publish_covered_keepout_ = declare_parameter<bool>(
        "publish_covered_keepout",
        publish_covered_keepout_);
    publish_terrain_features_ = declare_parameter<bool>(
        "publish_terrain_features",
        publish_terrain_features_);
    publish_feature_markers_ = declare_parameter<bool>(
        "publish_feature_markers",
        publish_feature_markers_);

    if (!std::isfinite(resolution_) || resolution_ <= 0.0) {
        RCLCPP_WARN(get_logger(), "resolution must be positive; using 0.10 m");
        resolution_ = 0.10;
    }
    if (!std::isfinite(map_width_) || map_width_ <= 0.0) {
        RCLCPP_WARN(get_logger(), "map_width must be positive; using 20.0 m");
        map_width_ = 20.0;
    }
    if (!std::isfinite(map_height_) || map_height_ <= 0.0) {
        RCLCPP_WARN(get_logger(), "map_height must be positive; using 20.0 m");
        map_height_ = 20.0;
    }
    if (!std::isfinite(recenter_distance_) || recenter_distance_ < 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "recenter_distance must not be negative; using 2.0 m");
        recenter_distance_ = 2.0;
    }
    if (!std::isfinite(self_filter_radius_) || self_filter_radius_ < 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "self_filter_radius must not be negative; using 0.30 m");
        self_filter_radius_ = 0.30;
    }
    if (!std::isfinite(min_point_range_) || min_point_range_ < 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "min_point_range must not be negative; using 0.30 m");
        min_point_range_ = 0.30;
    }
    if (!std::isfinite(z_layer_merge_threshold_) ||
        z_layer_merge_threshold_ <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "z_layer_merge_threshold must be positive; using 0.10 m");
        z_layer_merge_threshold_ = 0.10;
    }
    if (!std::isfinite(ground_height_hint_) ||
        ground_height_hint_ <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "ground_height_hint must be positive; using 0.30 m");
        ground_height_hint_ = 0.30;
    }
    if (!std::isfinite(ground_height_search_half_range_) ||
        ground_height_search_half_range_ <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "ground_height_search_half_range must be positive; using 0.40 m");
        ground_height_search_half_range_ = 0.40;
    }
    if (!std::isfinite(ground_init_fit_radius_) ||
        ground_init_fit_radius_ <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "ground_init_fit_radius must be positive; using 2.50 m");
        ground_init_fit_radius_ = 2.50;
    }
    if (!std::isfinite(ground_init_duration_sec_) ||
        ground_init_duration_sec_ < 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "ground_init_duration_sec must not be negative; using 2.0 s");
        ground_init_duration_sec_ = 2.0;
    }
    if (!std::isfinite(seed_radius_) || seed_radius_ <= 0.0) {
        RCLCPP_WARN(get_logger(), "seed_radius must be positive; using 0.80 m");
        seed_radius_ = 0.80;
    }
    if (!std::isfinite(seed_height_tolerance_) ||
        seed_height_tolerance_ <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "seed_height_tolerance must be positive; using 0.15 m");
        seed_height_tolerance_ = 0.15;
    }
    if (seed_min_cells <= 0) {
        RCLCPP_WARN(get_logger(), "seed_min_cells must be positive; using 1");
    }
    seed_min_cells_ = seed_min_cells > 0
        ? static_cast<std::size_t>(seed_min_cells)
        : 1U;
    if (ground_layer_min_points <= 0) {
        RCLCPP_WARN(
            get_logger(),
            "ground_layer_min_points must be positive; using 1");
    }
    ground_layer_min_points_ = ground_layer_min_points > 0
        ? static_cast<std::size_t>(ground_layer_min_points)
        : 1U;
    if (!std::isfinite(propagation_max_slope_deg_) ||
        propagation_max_slope_deg_ < 0.0 ||
        propagation_max_slope_deg_ >= 89.0) {
        RCLCPP_WARN(
            get_logger(),
            "propagation_max_slope_deg must be in [0, 89); using 25 deg");
        propagation_max_slope_deg_ = 25.0;
    }
    if (!std::isfinite(propagation_height_tolerance_) ||
        propagation_height_tolerance_ < 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "propagation_height_tolerance must not be negative; using 0.02 m");
        propagation_height_tolerance_ = 0.02;
    }
    if (!std::isfinite(max_ground_step_) || max_ground_step_ <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "max_ground_step must be positive; using 0.10 m");
        max_ground_step_ = 0.10;
    }
    if (!std::isfinite(ground_update_rate_hz_) ||
        ground_update_rate_hz_ <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "ground_update_rate_hz must be positive; using 10.0 Hz");
        ground_update_rate_hz_ = 10.0;
    }
    if (!std::isfinite(ground_support_hold_time_sec_) ||
        ground_support_hold_time_sec_ < 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "ground_support_hold_time_sec must not be negative; using 0.50 s");
        ground_support_hold_time_sec_ = 0.50;
    }
    if (!std::isfinite(pca_radius_) || pca_radius_ <= 0.0) {
        RCLCPP_WARN(get_logger(), "pca_radius must be positive; using 0.30 m");
        pca_radius_ = 0.30;
    }
    if (pca_min_cells < 3) {
        RCLCPP_WARN(get_logger(), "pca_min_cells must be at least 3; using 3");
    }
    pca_min_cells_ = pca_min_cells >= 3
        ? static_cast<std::size_t>(pca_min_cells)
        : 3U;
    if (!std::isfinite(max_plane_residual_) || max_plane_residual_ <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "max_plane_residual must be positive; using 0.05 m");
        max_plane_residual_ = 0.05;
    }
    if (!std::isfinite(min_obstacle_height_) ||
        min_obstacle_height_ < 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "min_obstacle_height must not be negative; using 0.08 m");
        min_obstacle_height_ = 0.08;
    }
    if (!std::isfinite(robot_height_h1_) ||
        robot_height_h1_ <= min_obstacle_height_) {
        RCLCPP_WARN(
            get_logger(),
            "robot_height_h1 must exceed min_obstacle_height; "
            "using min_obstacle_height + 1.00 m");
        robot_height_h1_ = min_obstacle_height_ + 1.00;
    }
    // h2 必须落在 (min_obstacle_height, h1] 内；越界时收敛到合法区间。
    if (!std::isfinite(robot_height_h2_) ||
        robot_height_h2_ <= min_obstacle_height_ ||
        robot_height_h2_ > robot_height_h1_) {
        RCLCPP_WARN(
            get_logger(),
            "robot_height_h2 must be in (min_obstacle_height, "
            "robot_height_h1]; clamping");
        robot_height_h2_ = std::clamp(
            robot_height_h2_,
            min_obstacle_height_ + 0.01,
            robot_height_h1_);
    }
    if (robot_form_initial != 1 && robot_form_initial != 2) {
        RCLCPP_WARN(
            get_logger(),
            "robot_form_initial must be 1 (h1) or 2 (h2); using 1");
    }
    robot_form_ = robot_form_initial == 2
        ? RobotForm::kH2
        : RobotForm::kH1;
    covered_lethal_dilation_cells_ = lethal_dilation_cells >= 0
        ? static_cast<std::size_t>(lethal_dilation_cells)
        : 0U;
    if (!std::isfinite(obstacle_ground_search_radius_) ||
        obstacle_ground_search_radius_ < 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "obstacle_ground_search_radius must not be negative; using 0.30 m");
        obstacle_ground_search_radius_ = 0.30;
    }
    if (min_obstacle_points <= 0) {
        RCLCPP_WARN(get_logger(), "min_obstacle_points must be positive; using 3");
    }
    min_obstacle_points_ = min_obstacle_points > 0
        ? static_cast<std::size_t>(min_obstacle_points)
        : 3U;
    if (!std::isfinite(obstacle_hold_time_sec_) ||
        obstacle_hold_time_sec_ < 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "obstacle_hold_time_sec must not be negative; using 0.50 s");
        obstacle_hold_time_sec_ = 0.50;
    }
    if (ceiling_min_points <= 0) {
        RCLCPP_WARN(
            get_logger(),
            "ceiling_min_points must be positive; using 2");
    }
    ceiling_min_points_ = ceiling_min_points > 0
        ? static_cast<std::size_t>(ceiling_min_points)
        : 2U;
    if (!std::isfinite(clearance_margin_) || clearance_margin_ < 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "clearance_margin must not be negative; using 0.10 m");
        clearance_margin_ = 0.10;
    }
    if (!std::isfinite(clearance_visualization_max_height_) ||
        clearance_visualization_max_height_ <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "clearance_visualization_max_height must be positive; "
            "using 2.50 m");
        clearance_visualization_max_height_ = 2.50;
    }
    if (!std::isfinite(slope_visualization_max_deg_) ||
        slope_visualization_max_deg_ <= 0.0 ||
        slope_visualization_max_deg_ > 90.0) {
        RCLCPP_WARN(
            get_logger(),
            "slope_visualization_max_deg must be in (0, 90]; using 25 deg");
        slope_visualization_max_deg_ = 25.0;
    }
    if (!std::isfinite(preferred_slope_deg_) ||
        preferred_slope_deg_ < 0.0 ||
        preferred_slope_deg_ >= 90.0) {
        RCLCPP_WARN(
            get_logger(),
            "preferred_slope_deg must be in [0, 90); using 10 deg");
        preferred_slope_deg_ = 10.0;
    }
    if (!std::isfinite(lethal_slope_deg_) ||
        lethal_slope_deg_ <= preferred_slope_deg_ ||
        lethal_slope_deg_ > 90.0) {
        lethal_slope_deg_ = std::min(90.0, preferred_slope_deg_ + 15.0);
        RCLCPP_WARN(
            get_logger(),
            "lethal_slope_deg must exceed preferred_slope_deg and be at "
            "most 90 deg; using %.1f deg",
            lethal_slope_deg_);
    }
    if (!std::isfinite(robot_footprint_width_) ||
        robot_footprint_width_ <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "robot_footprint_width must be positive; using 0.50 m");
        robot_footprint_width_ = 0.50;
    }
    if (!std::isfinite(min_covered_region_area_) ||
        min_covered_region_area_ < 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "min_covered_region_area must not be negative; using 0 "
            "(derive from footprint)");
        min_covered_region_area_ = 0.0;
    }
    if (!std::isfinite(feature_track_distance_) ||
        feature_track_distance_ <= 0.0) {
        RCLCPP_WARN(
            get_logger(),
            "feature_track_distance must be positive; using 1.50 m");
        feature_track_distance_ = 1.50;
    }
    covered_keepout_inflation_cells_ = keepout_inflation_cells >= 0
        ? static_cast<std::size_t>(keepout_inflation_cells)
        : 0U;
    ground_update_period_ns_ = std::max<std::int64_t>(
        1LL,
        static_cast<std::int64_t>(std::llround(
            1.0e9 / ground_update_rate_hz_)));
    ground_support_hold_time_ns_ = std::max<std::int64_t>(
        0LL,
        static_cast<std::int64_t>(std::llround(
            ground_support_hold_time_sec_ * 1.0e9)));
    obstacle_hold_time_ns_ = std::max<std::int64_t>(
        0LL,
        static_cast<std::int64_t>(std::llround(
            obstacle_hold_time_sec_ * 1.0e9)));

    if (cloud_topic_.empty()) cloud_topic_ = "/cloud_registered";
    if (odom_topic_.empty()) odom_topic_ = "/Odometry";
    if (odom_frame_.empty()) odom_frame_ = "odom";
    if (base_frame_.empty()) base_frame_ = "base_link";

    resetGroundInitializationLocked();
}

void TerrainMappingNode::onCloud(const CloudMsg::ConstSharedPtr msg) {

    if (!msg || msg->data.empty() || msg->width == 0 || msg->height == 0) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring empty registered cloud");
        return;
    }

    if (msg->header.frame_id != odom_frame_) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring cloud in frame '%s'; expected '%s'",
            msg->header.frame_id.c_str(),
            odom_frame_.c_str());
        return;
    }

    bool has_x = false;
    bool has_y = false;
    bool has_z = false;
    bool valid_xyz_types = true;
    for (const auto & field : msg->fields) {

        if (field.name == "x") {
            has_x = true;
            valid_xyz_types = valid_xyz_types &&
                field.datatype == sensor_msgs::msg::PointField::FLOAT32;
        } else if (field.name == "y") {
            has_y = true;
            valid_xyz_types = valid_xyz_types &&
                field.datatype == sensor_msgs::msg::PointField::FLOAT32;
        } else if (field.name == "z") {
            has_z = true;
            valid_xyz_types = valid_xyz_types &&
                field.datatype == sensor_msgs::msg::PointField::FLOAT32;
        }
    }
    if (!has_x || !has_y || !has_z) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring cloud without x/y/z fields");
        return;
    }
    if (!valid_xyz_types) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring cloud with non-FLOAT32 x/y/z fields");
        return;
    }

    const auto stamp_ns = stampToNanoseconds(msg->header.stamp);
    if (stamp_ns < 0) return;

    // 将点云添加到待处理队列中
    {
        std::lock_guard<std::mutex> lock(sync_mutex_);
        const auto insertion = std::upper_bound(
            pending_clouds_.begin(),
            pending_clouds_.end(),
            stamp_ns,
            [](std::int64_t stamp, const PendingCloud &pending) {
                return stamp < pending.stamp_ns;
            });
        pending_clouds_.insert(insertion, PendingCloud{stamp_ns, msg});
    }

    tryMatchPendingClouds();
}

/**
 * @brief 处理匹配到的点云
 * @param matched_input 匹配到的点云和里程计样本
 */
void TerrainMappingNode::processMatchedCloud(
    const MatchedInput &matched_input
) {

    if (!matched_input.cloud) return;

    const auto stamp_ns = stampToNanoseconds(
        matched_input.cloud->header.stamp);

    std::vector<TerrainPoint> filtered_points;
    bool ground_support_updated = false;
    if (!processSynchronizedCloud(
            *matched_input.cloud,
            matched_input.odom,
            filtered_points,
            &ground_support_updated)) {
        return;
    }

    publishDebugOutputs(
        *matched_input.cloud,
        filtered_points,
        ground_support_updated);

    RCLCPP_DEBUG(
        get_logger(),
        "Processed cloud stamp %ld with odometry stamp %ld: %zu points",
        static_cast<long>(stamp_ns),
        static_cast<long>(matched_input.odom.stamp_ns),
        filtered_points.size());
}

void TerrainMappingNode::onOdom(const OdomMsg::ConstSharedPtr msg) {

    if (!msg) return;

    if (msg->header.frame_id != odom_frame_) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring odometry in frame '%s'; expected '%s'",
            msg->header.frame_id.c_str(),
            odom_frame_.c_str());
        return;
    }
    if (!msg->child_frame_id.empty() && msg->child_frame_id != base_frame_) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring odometry child frame '%s'; expected '%s'",
            msg->child_frame_id.c_str(),
            base_frame_.c_str());
        return;
    }

    const auto & position = msg->pose.pose.position;
    const auto & orientation = msg->pose.pose.orientation;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(position.z) || !std::isfinite(orientation.x) ||
        !std::isfinite(orientation.y) || !std::isfinite(orientation.z) ||
        !std::isfinite(orientation.w)) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring odometry with non-finite pose");
        return;
    }

    OdomSample odom_sample;
    odom_sample.stamp_ns = stampToNanoseconds(msg->header.stamp);
    if (odom_sample.stamp_ns < 0) return;

    odom_sample.position_x = position.x;
    odom_sample.position_y = position.y;
    odom_sample.position_z = position.z;
    odom_sample.orientation_w = orientation.w;
    odom_sample.orientation_x = orientation.x;
    odom_sample.orientation_y = orientation.y;
    odom_sample.orientation_z = orientation.z;

    // 检查是否有时间倒退，如果有则清空缓冲区
    bool time_moved_backwards = false;
    {
        std::lock_guard<std::mutex> lock(sync_mutex_);
        time_moved_backwards = !odom_buffer_.empty() &&
            odom_sample.stamp_ns < odom_buffer_.back().stamp_ns;
        if (time_moved_backwards) {

            odom_buffer_.clear();
            pending_clouds_.clear();
        }
        trimOdomBufferLocked();
        odom_buffer_.push_back(odom_sample);
    }

    if (time_moved_backwards) {

        resetTerrainGrid();
        RCLCPP_WARN(
            get_logger(),
            "Odometry time moved backwards; reset synchronization and terrain map");
    }

    tryMatchPendingClouds();
}

/**
 * @brief 处理同步的点云数据，将其转换为地形点并插入到地形栅格中。
 * @param cloud 点云数据。
 * @param matched_odom 与点云对应的里程计样本。
 * @param filtered_points 过滤后的地形点列表。
 * @return bool 处理成功返回 true，否则返回 false。
 */
bool TerrainMappingNode::processSynchronizedCloud(
    const CloudMsg &cloud,
    const OdomSample &matched_odom,
    std::vector<TerrainPoint> &filtered_points,
    bool *ground_support_updated
) {

    filtered_points.clear();
    if (ground_support_updated)
        *ground_support_updated = false;
    const std::size_t input_point_count =
        static_cast<std::size_t>(cloud.width) *
        static_cast<std::size_t>(cloud.height);
    filtered_points.reserve(std::min(input_point_count, std::size_t(100000U)));

    std::lock_guard<std::mutex> lock(terrain_mutex_);
    last_robot_x_ = matched_odom.position_x;
    last_robot_y_ = matched_odom.position_y;
    if (!terrain_grid_initialized_) {

        initializeTerrainGridLocked(
            matched_odom.position_x,
            matched_odom.position_y
        );
    } else {

        recenterTerrainGridLocked(
            matched_odom.position_x,
            matched_odom.position_y
        );
    }

    try {

        // 检查点云所有点
        sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud, "z");

        for (; iter_x != iter_x.end(); ++ iter_x, ++ iter_y, ++ iter_z) {

            const TerrainPoint point{
                *iter_x,
                *iter_y,
                *iter_z
            };
            if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
                !std::isfinite(point.z))
                continue;

            // calculate twist
            const double dx = static_cast<double>(point.x) -
                matched_odom.position_x;
            const double dy = static_cast<double>(point.y) -
                matched_odom.position_y;
            const double dz = static_cast<double>(point.z) -
                matched_odom.position_z;
            const double horizontal_range = std::hypot(dx, dy);
            const double point_range = std::sqrt(
                dx * dx + dy * dy + dz * dz);
            if (horizontal_range < self_filter_radius_ ||
                point_range < min_point_range_)
                continue;

            std::size_t cell_index = 0U;
            if (!worldToGridLocked(point.x, point.y, cell_index))
                continue;

            insertTerrainPointLocked(point);
            filtered_points.push_back(point);
        }

        // 检查是否需要更新地面支撑（时间回退或达到更新周期）
        const bool time_moved_backwards =
            last_ground_update_stamp_ns_ >= 0 &&
            matched_odom.stamp_ns < last_ground_update_stamp_ns_;
        const bool update_due =
            last_ground_update_stamp_ns_ < 0 ||
            time_moved_backwards ||
            matched_odom.stamp_ns - last_ground_update_stamp_ns_ >=
                ground_update_period_ns_;
        if (update_due) {

            last_ground_update_stamp_ns_ = matched_odom.stamp_ns;
            if (ground_support_updated)
                *ground_support_updated = true;

            std::size_t seed_count = 0U;
            std::size_t support_count = 0U;
            TerrainPoint expected_ground;
            std::size_t ground_fit_count = 0U;
            if (updateGroundInitializationLocked(matched_odom)) {

                updateGroundSupportLocked(
                    matched_odom,
                    seed_count,
                    support_count,
                    expected_ground);
                ground_fit_count = updateGroundFitsLocked();
            }
            const std::size_t active_support_count =
                static_cast<std::size_t>(std::count_if(
                    terrain_grid_.cbegin(),
                    terrain_grid_.cend(),
                    [](const TerrainCell &cell) {
                        return cell.support_valid;
                    }));
            if (ground_height_initialized_) {

                if (seed_count == 0U) {

                    RCLCPP_WARN_THROTTLE(
                        get_logger(), *get_clock(), 2000,
                        "No ground seed near expected point [%.2f %.2f %.2f]; "
                        "adopted_height=%.3f holding=%zu fitted=%zu",
                        expected_ground.x,
                        expected_ground.y,
                        expected_ground.z,
                        base_to_ground_height_,
                        active_support_count,
                        ground_fit_count);
                } else {

                    RCLCPP_INFO_THROTTLE(
                        get_logger(), *get_clock(), 2000,
                        "Ground support: adopted_height=%.3f expected_z=%.3f "
                        "seeds=%zu "
                        "connected=%zu active=%zu fitted=%zu",
                        base_to_ground_height_,
                        expected_ground.z,
                        seed_count,
                        support_count,
                        active_support_count,
                        ground_fit_count);
                }
            }
        }

        // 使用最近一次地面模型累计当前批次的障碍命中。
        for (const auto &point : filtered_points)
            updateObstacleEvidenceLocked(point, matched_odom.stamp_ns);
        if (update_due) {
            expireObstacleEvidenceLocked(matched_odom.stamp_ns);
            updateCeilingCandidatesLocked();
            updateLethalDilationLocked();
        }
    } catch (const std::exception & error) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring malformed point cloud: %s", error.what());
        filtered_points.clear();
        return false;
    }

    return true;
}

void TerrainMappingNode::initializeTerrainGridLocked(
    double center_x,
    double center_y
) {

    terrain_grid_width_cells_ = std::max<std::size_t>(
        1U,
        static_cast<std::size_t>(std::ceil(map_width_ / resolution_))
    );
    terrain_grid_height_cells_ = std::max<std::size_t>(
        1U,
        static_cast<std::size_t>(std::ceil(map_height_ / resolution_))
    );
    terrain_grid_.assign(
        terrain_grid_width_cells_ * terrain_grid_height_cells_,
        TerrainCell{}
    );
    // 初始化栅格地图左下角原点
    terrain_origin_x_ = center_x -
        0.5 * static_cast<double>(terrain_grid_width_cells_) * resolution_;
    terrain_origin_y_ = center_y -
        0.5 * static_cast<double>(terrain_grid_height_cells_) * resolution_;
    terrain_grid_initialized_ = true;
    last_ground_update_stamp_ns_ = -1;
}

void TerrainMappingNode::resetTerrainGrid() {

    std::lock_guard<std::mutex> lock(terrain_mutex_);
    terrain_grid_.clear();
    terrain_grid_width_cells_ = 0U;
    terrain_grid_height_cells_ = 0U;
    terrain_origin_x_ = 0.0;
    terrain_origin_y_ = 0.0;
    terrain_grid_initialized_ = false;
    last_ground_update_stamp_ns_ = -1;
    resetGroundInitializationLocked();
    resetCoveredFeatureTrackingLocked();
}

void TerrainMappingNode::recenterTerrainGridLocked(
    double robot_x,
    double robot_y
) {

    if (!terrain_grid_initialized_) {

        initializeTerrainGridLocked(robot_x, robot_y);
        return;
    }

    const double current_center_x = terrain_origin_x_ +
        0.5 * static_cast<double>(terrain_grid_width_cells_) * resolution_;
    const double current_center_y = terrain_origin_y_ +
        0.5 * static_cast<double>(terrain_grid_height_cells_) * resolution_;
    const double offset_x = robot_x - current_center_x;
    const double offset_y = robot_y - current_center_y;
    if (std::hypot(offset_x, offset_y) <= recenter_distance_)
        return;

    // calculate twist
    std::int64_t shift_x = static_cast<std::int64_t>(
        std::llround(offset_x / resolution_));
    std::int64_t shift_y = static_cast<std::int64_t>(
        std::llround(offset_y / resolution_));
    if (shift_x == 0 && offset_x != 0.0)
        shift_x = offset_x > 0.0 ? 1 : -1;
    if (shift_y == 0 && offset_y != 0.0)
        shift_y = offset_y > 0.0 ? 1 : -1;

    const auto width = static_cast<std::int64_t>(terrain_grid_width_cells_);
    const auto height = static_cast<std::int64_t>(terrain_grid_height_cells_);
    if (std::abs(shift_x) >= width || std::abs(shift_y) >= height) {

        // 超出边界，重新初始化栅格地图
        initializeTerrainGridLocked(robot_x, robot_y);
        return;
    }

    // 移动栅格地图
    std::vector<TerrainCell> shifted_grid(terrain_grid_.size());
    for (std::size_t y = 0U; y < terrain_grid_height_cells_; ++ y) {

        for (std::size_t x = 0U; x < terrain_grid_width_cells_; ++ x) {

            const auto new_x = static_cast<std::int64_t>(x) - shift_x;
            const auto new_y = static_cast<std::int64_t>(y) - shift_y;
            if (new_x < 0 || new_x >= width || new_y < 0 || new_y >= height)
                continue;

            const std::size_t old_index =
                y * terrain_grid_width_cells_ + x;
            const std::size_t new_index =
                static_cast<std::size_t>(new_y) * terrain_grid_width_cells_ +
                static_cast<std::size_t>(new_x);
            shifted_grid[new_index] = terrain_grid_[old_index];
        }
    }

    terrain_grid_.swap(shifted_grid);
    terrain_origin_x_ += static_cast<double>(shift_x) * resolution_;
    terrain_origin_y_ += static_cast<double>(shift_y) * resolution_;
}

/**
 * @brief 将世界坐标转换为栅格地图索引
 * @param x 世界坐标 x
 * @param y 世界坐标 y
 * @param cell_index 栅格地图索引
 * @return bool 转换成功返回 true，否则返回 false
 */
bool TerrainMappingNode::worldToGridLocked(
    double x,
    double y,
    std::size_t &cell_index
) const {

    const auto grid_x = static_cast<std::int64_t>(
        std::floor((x - terrain_origin_x_) / resolution_));
    const auto grid_y = static_cast<std::int64_t>(
        std::floor((y - terrain_origin_y_) / resolution_));
    if (grid_x < 0 || grid_y < 0 ||
        grid_x >= static_cast<std::int64_t>(terrain_grid_width_cells_) ||
        grid_y >= static_cast<std::int64_t>(terrain_grid_height_cells_))
        return false;

    cell_index = static_cast<std::size_t>(grid_y) *
        terrain_grid_width_cells_ + static_cast<std::size_t>(grid_x);
    return true;
}

/**
 * @brief 往地图插入地形点
 * @param point 地形点
 */
void TerrainMappingNode::insertTerrainPointLocked(
    const TerrainPoint &point
) {

    std::size_t cell_index = 0U;
    if (!worldToGridLocked(point.x, point.y, cell_index))
        return;

    auto &cell = terrain_grid_[cell_index];
    cell.observed = true;
    ++ cell.point_count;
    cell.min_z = std::min(cell.min_z, point.z);
    cell.max_z = std::max(cell.max_z, point.z);
    cell.z_sum += static_cast<double>(point.z);
    updateZLayersLocked(cell, point.z);
}

/**
 * @brief 更新某个 cell 的所有地形层
 * @param cell 地形单元格
 * @param z 地形点高度
 */
void TerrainMappingNode::updateZLayersLocked(TerrainCell &cell, float z) {

    std::size_t nearest_layer = 0U;
    float nearest_distance = std::numeric_limits<float>::infinity();
    for (std::size_t index = 0U; index < cell.z_layer_count; ++ index) {

        const float distance = std::abs(cell.z_layers[index].center_z - z);
        if (distance < nearest_distance) {

            nearest_distance = distance;
            nearest_layer = index;
        }
    }

    if (cell.z_layer_count < kTerrainMaxZLayers &&
        (cell.z_layer_count == 0U ||
         nearest_distance > static_cast<float>(z_layer_merge_threshold_))) {

        auto & layer = cell.z_layers[cell.z_layer_count++];
        layer.center_z = z;
        layer.point_count = 1U;
        layer.min_z = z;
        layer.max_z = z;
        return;
    }

    // 层数达到上限时合并到最近层，保证每个格子的内存固定。
    auto & layer = cell.z_layers[nearest_layer];
    ++ layer.point_count;
    layer.center_z +=
        (z - layer.center_z) / static_cast<float>(layer.point_count);
    layer.min_z = std::min(layer.min_z, z);
    layer.max_z = std::max(layer.max_z, z);
}

bool TerrainMappingNode::computeBaseZAxis(
    const OdomSample &odom,
    TerrainPoint &base_z_axis
) const {

    const double norm = std::sqrt(
        odom.orientation_x * odom.orientation_x +
        odom.orientation_y * odom.orientation_y +
        odom.orientation_z * odom.orientation_z +
        odom.orientation_w * odom.orientation_w);
    if (!std::isfinite(norm) || norm < 1e-9)
        return false;

    const double x = odom.orientation_x / norm;
    const double y = odom.orientation_y / norm;
    const double z = odom.orientation_z / norm;
    const double w = odom.orientation_w / norm;
    base_z_axis.x = static_cast<float>(2.0 * (x * z + w * y));
    base_z_axis.y = static_cast<float>(2.0 * (y * z - w * x));
    base_z_axis.z = static_cast<float>(1.0 - 2.0 * (x * x + y * y));
    return std::isfinite(base_z_axis.x) &&
        std::isfinite(base_z_axis.y) &&
        std::isfinite(base_z_axis.z);
}

/**
 * @brief 拟合启动阶段的地面平面，并估计 base_link 到地面的高度。
 *
 * 计算流程（所有向量均为 odom 系）：
 *
 * 1. 由四元数求机体 Z 轴方向 base_z（旋转矩阵第三列，见 computeBaseZAxis）。
 *
 * 2. 由 ground_height_hint 猜测机器人脚下地面点：
 *        hinted_ground = base_position - ground_height_hint * base_z
 *
 * 3. 只在 hinted_ground 水平距离 ground_init_fit_radius 内的格子中采样：
 *    对每个格子的每个 Z 层，计算该层沿机体 Z 轴到机器人的距离：
 *        height_along_base_z = base_z · (base_position - point)
 *    与猜测高度的偏差：
 *        difference = |height_along_base_z - ground_height_hint|
 *    只保留：层点数足够、位于机器人下方（height_along_base_z > 0）、
 *    偏差在 ground_height_search_half_range 内、且是本格最接近 hint 的层；
 *    每个格子最多贡献一个地面候选样本 (center_x, center_y, layer.center_z)。
 *
 * 4. 对全部候选样本做 PCA：
 *        centroid = (1/N) · Σ sample_i
 *        cov      = (1/N) · Σ (sample_i - centroid)(sample_i - centroid)^T
 *    协方差最小特征值对应的特征向量即平面法向量 normal（法向量 z<0 时取反）。
 *
 * 5. 平面质量校验：
 *        slope_deg = atan2(√(nx² + ny²), nz)         必须 ≤ propagation_max_slope_deg
 *        residual  = √(最大(0, 最小特征值))            必须 ≤ max_plane_residual
 *
 * 6. 求 base_link 沿 base_z 到拟合平面的距离：
 *        base_height = normal · (base_position - centroid) / (normal · base_z)
 *    要求 base_height > 0，且 |base_height - ground_height_hint| 不超过搜索半宽。
 *
 * 7. 输出平面参数：锚点 = base_position - base_height * base_z，
 *    并把 base_height 写入 base_to_ground_height_ 完成初始化。
 *
 * @param odom 当前里程计样本。
 * @param plane 拟合得到的初始地面平面。
 * @param candidate_count 参与拟合的候选样本数量（诊断用）。
 * @return 拟合成功返回 true，否则返回 false。
 */
bool TerrainMappingNode::fitInitialGroundPlaneLocked(
    const OdomSample &odom,
    InitialGroundPlane &plane,
    std::size_t &candidate_count
) const {

    candidate_count = 0U;
    TerrainPoint base_z_axis;
    if (!computeBaseZAxis(odom, base_z_axis))
        return false;

    const Eigen::Vector3d base_position(
        odom.position_x,
        odom.position_y,
        odom.position_z);
    const Eigen::Vector3d base_z(
        base_z_axis.x,
        base_z_axis.y,
        base_z_axis.z);
    const Eigen::Vector3d hinted_ground =
        base_position - ground_height_hint_ * base_z;

    std::vector<Eigen::Vector3d> samples;
    samples.reserve(terrain_grid_.size());
    for (std::size_t index = 0U; index < terrain_grid_.size(); ++index) {

        const std::size_t grid_x = index % terrain_grid_width_cells_;
        const std::size_t grid_y = index / terrain_grid_width_cells_;
        const double center_x = terrain_origin_x_ +
            (static_cast<double>(grid_x) + 0.5) * resolution_;
        const double center_y = terrain_origin_y_ +
            (static_cast<double>(grid_y) + 0.5) * resolution_;
        if (std::hypot(
                center_x - hinted_ground.x(),
                center_y - hinted_ground.y()) > ground_init_fit_radius_)
            continue;

        const auto &cell = terrain_grid_[index];
        double best_difference = std::numeric_limits<double>::infinity();
        double selected_z = 0.0;
        // 搜索每个栅格每层候选筛选出适合进入拟合采样候选
        for (std::size_t layer_index = 0U;
             layer_index < cell.z_layer_count;
             ++layer_index) {

            const auto &layer = cell.z_layers[layer_index];
            if (layer.point_count < ground_layer_min_points_)
                continue;

            const Eigen::Vector3d point(center_x, center_y, layer.center_z);
            const double height_along_base_z =
                base_z.dot(base_position - point);
            const double difference = std::abs(
                height_along_base_z - ground_height_hint_);
            if (height_along_base_z <= 0.0 ||
                difference > ground_height_search_half_range_ ||
                difference >= best_difference)
                continue;

            best_difference = difference;
            selected_z = layer.center_z;
        }
        if (std::isfinite(best_difference))
            samples.emplace_back(center_x, center_y, selected_z);
    }

    candidate_count = samples.size();
    if (samples.size() < pca_min_cells_)
        return false;

    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const auto &sample : samples)
        centroid += sample;
    centroid /= static_cast<double>(samples.size());

    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto &sample : samples) {

        const Eigen::Vector3d centered = sample - centroid;
        covariance.noalias() += centered * centered.transpose();
    }
    covariance /= static_cast<double>(samples.size());

    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success)
        return false;

    const Eigen::Vector3d eigenvalues = solver.eigenvalues();
    if (!eigenvalues.allFinite() || eigenvalues[1] <= 1e-8)
        return false;

    Eigen::Vector3d normal = solver.eigenvectors().col(0);
    if (!normal.allFinite())
        return false;
    if (normal.z() < 0.0)
        normal = -normal;

    constexpr double kPi = 3.14159265358979323846;
    const double slope_deg = std::atan2(
        std::hypot(normal.x(), normal.y()), normal.z()) * 180.0 / kPi;
    const double residual = std::sqrt(std::max(0.0, eigenvalues[0]));
    if (!std::isfinite(slope_deg) ||
        slope_deg > propagation_max_slope_deg_ ||
        !std::isfinite(residual) ||
        residual > max_plane_residual_)
        return false;

    const double denominator = normal.dot(base_z);
    if (!std::isfinite(denominator) || denominator <= 1e-3)
        return false;

    const double base_height = normal.dot(base_position - centroid) /
        denominator;
    if (!std::isfinite(base_height) || base_height <= 0.0 ||
        std::abs(base_height - ground_height_hint_) >
            ground_height_search_half_range_)
        return false;

    // 计算拟合平面的锚点和法线
    const Eigen::Vector3d anchor = base_position - base_height * base_z;
    plane.centroid = {
        static_cast<float>(centroid.x()),
        static_cast<float>(centroid.y()),
        static_cast<float>(centroid.z())};
    plane.normal = {
        static_cast<float>(normal.x()),
        static_cast<float>(normal.y()),
        static_cast<float>(normal.z())};
    plane.anchor = {
        static_cast<float>(anchor.x()),
        static_cast<float>(anchor.y()),
        static_cast<float>(anchor.z())};
    plane.residual = residual;
    plane.base_height = base_height;
    plane.sample_count = samples.size();
    plane.stamp_ns = odom.stamp_ns;
    return true;
}

bool TerrainMappingNode::updateGroundInitializationLocked(
    const OdomSample &odom
) {

    TerrainPoint base_z_axis;
    const bool base_z_valid = computeBaseZAxis(odom, base_z_axis);
    if (ground_height_initialized_) {

        // 只移动可视化平面的中心；锁定的高度和拟合法向量保持不变。
        if (base_z_valid) {

            initial_ground_plane_.anchor = {
                static_cast<float>(
                    odom.position_x - base_to_ground_height_ * base_z_axis.x),
                static_cast<float>(
                    odom.position_y - base_to_ground_height_ * base_z_axis.y),
                static_cast<float>(
                    odom.position_z - base_to_ground_height_ * base_z_axis.z)};
            initial_ground_plane_.stamp_ns = odom.stamp_ns;
        }
        return true;
    }

    // 拟合完成前先发布 hint 参考平面，便于在 RViz 中检查搜索高度。
    // 该平面只用于可视化，不会写入实际地面高度或启动后续传播。
    if (base_z_valid) {

        InitialGroundPlane hint_plane;
        hint_plane.normal = base_z_axis;
        hint_plane.anchor = {
            static_cast<float>(
                odom.position_x - ground_height_hint_ * base_z_axis.x),
            static_cast<float>(
                odom.position_y - ground_height_hint_ * base_z_axis.y),
            static_cast<float>(
                odom.position_z - ground_height_hint_ * base_z_axis.z)};
        hint_plane.centroid = hint_plane.anchor;
        hint_plane.base_height = ground_height_hint_;
        hint_plane.sample_count = 0U;
        hint_plane.stamp_ns = odom.stamp_ns;
        initial_ground_plane_ = hint_plane;
        initial_ground_plane_valid_ = true;
    }

    if (ground_initialization_start_stamp_ns_ < 0 ||
        odom.stamp_ns < ground_initialization_start_stamp_ns_) {
        ground_initialization_start_stamp_ns_ = odom.stamp_ns;
    }

    const auto wait_ns = static_cast<std::int64_t>(std::llround(
        ground_init_duration_sec_ * 1.0e9));
    const auto elapsed_ns =
        odom.stamp_ns - ground_initialization_start_stamp_ns_;
    if (elapsed_ns < wait_ns) {

        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ground initialization PENDING: collecting %.1f / %.1f s; "
            "hint=%.3f is visualization/search only, adopted=none",
            static_cast<double>(elapsed_ns) * 1.0e-9,
            ground_init_duration_sec_,
            ground_height_hint_);
        return false;
    }

    InitialGroundPlane plane;
    std::size_t candidate_count = 0U;
    if (!fitInitialGroundPlaneLocked(odom, plane, candidate_count)) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ground initialization FAILED (will retry): candidates=%zu "
            "hint=%.3f search=+/-%.3f adopted=none",
            candidate_count,
            ground_height_hint_,
            ground_height_search_half_range_);
        return false;
    }

    base_to_ground_height_ = plane.base_height;
    ground_height_initialized_ = true;
    initial_ground_plane_ = plane;
    initial_ground_plane_valid_ = true;
    RCLCPP_INFO(
        get_logger(),
        "Ground initialization SUCCEEDED: hint=%.3f adopted_height=%.3f "
        "cells=%zu residual=%.3f normal=[%.3f %.3f %.3f]",
        ground_height_hint_,
        base_to_ground_height_,
        plane.sample_count,
        plane.residual,
        plane.normal.x,
        plane.normal.y,
        plane.normal.z);
    return true;
}

void TerrainMappingNode::resetGroundInitializationLocked() {

    base_to_ground_height_ = 0.0;
    ground_initialization_start_stamp_ns_ = -1;
    ground_height_initialized_ = false;
    initial_ground_plane_valid_ = false;
    initial_ground_plane_ = InitialGroundPlane{};
}

/**
 * @brief 根据里程计计算预期地面点位置。
 * @param odom 里程计样本。
 * @param expected_ground 计算得到的地面点位置。
 * @return 计算成功返回 true，否则返回 false。
 */
bool TerrainMappingNode::computeExpectedGroundPoint(
    const OdomSample &odom,
    TerrainPoint &expected_ground
) const {

    if (!ground_height_initialized_ || base_to_ground_height_ <= 0.0)
        return false;

    TerrainPoint base_z_axis;
    if (!computeBaseZAxis(odom, base_z_axis))
        return false;

    expected_ground.x = static_cast<float>(
        odom.position_x - base_to_ground_height_ * base_z_axis.x);
    expected_ground.y = static_cast<float>(
        odom.position_y - base_to_ground_height_ * base_z_axis.y);
    expected_ground.z = static_cast<float>(
        odom.position_z - base_to_ground_height_ * base_z_axis.z);
    return std::isfinite(expected_ground.x) &&
        std::isfinite(expected_ground.y) &&
        std::isfinite(expected_ground.z);
}

bool TerrainMappingNode::selectLayerNearHeight(
    const TerrainCell &cell,
    float reference_z,
    float max_height_difference,
    float &selected_z
) const {

    float best_difference = std::numeric_limits<float>::infinity();
    bool found = false;
    for (std::size_t index = 0U; index < cell.z_layer_count; ++ index) {

        const auto &layer = cell.z_layers[index];
        if (layer.point_count < ground_layer_min_points_)
            continue;

        const float difference = std::abs(layer.center_z - reference_z);
        if (difference <= max_height_difference && difference < best_difference) {
            best_difference = difference;
            selected_z = layer.center_z;
            found = true;
        }
    }
    return found;
}

void TerrainMappingNode::updateGroundSupportLocked(
    const OdomSample &odom,
    std::size_t &seed_count,
    std::size_t &support_count,
    TerrainPoint &expected_ground
) {

    seed_count = 0U;
    support_count = 0U;
    for (auto &cell : terrain_grid_) {

        cell.support_seed = false;
        if (!cell.support_valid)
            continue;

        const bool invalid_stamp = cell.support_update_stamp_ns < 0 ||
            odom.stamp_ns < cell.support_update_stamp_ns;
        const bool expired = !invalid_stamp &&
            odom.stamp_ns - cell.support_update_stamp_ns >
                ground_support_hold_time_ns_;
        if (invalid_stamp || expired) {
            cell.support_valid = false;
            cell.support_z = std::numeric_limits<float>::quiet_NaN();
            cell.support_update_stamp_ns = -1;
        }
    }

    if (!computeExpectedGroundPoint(odom, expected_ground)) // 扩展失败
        return;

    struct SeedCandidate {
        std::size_t index{0U};
        float z{0.0F};
    };
    std::vector<SeedCandidate> candidates;
    std::vector<float> candidate_heights;
    for (std::size_t grid_y = 0U;
         grid_y < terrain_grid_height_cells_;
         ++ grid_y
    ) {

        for (std::size_t grid_x = 0U;
             grid_x < terrain_grid_width_cells_;
             ++ grid_x
        ) {

            const double center_x = terrain_origin_x_ +
                (static_cast<double>(grid_x) + 0.5) * resolution_;
            const double center_y = terrain_origin_y_ +
                (static_cast<double>(grid_y) + 0.5) * resolution_;
            if (std::hypot(
                    center_x - expected_ground.x,
                    center_y - expected_ground.y) > seed_radius_)
                continue;

            const std::size_t index =
                grid_y * terrain_grid_width_cells_ + grid_x;
            float selected_z = 0.0F;
            // 选择最近的高度层作为候选
            if (!selectLayerNearHeight(
                    terrain_grid_[index],
                    expected_ground.z,
                    static_cast<float>(seed_height_tolerance_),
                    selected_z))
                continue;

            // 候选点高度加入列表
            candidates.push_back({index, selected_z});
            candidate_heights.push_back(selected_z);
        }
    }

    if (candidates.size() < seed_min_cells_)
        return;

    std::sort(candidate_heights.begin(), candidate_heights.end());
    const float median_height =
        candidate_heights[candidate_heights.size() / 2U];
    // 基于中位数高度筛选候选点
    std::vector<SeedCandidate> accepted_seeds;
    accepted_seeds.reserve(candidates.size());
    for (const auto &candidate : candidates) {

        if (std::abs(candidate.z - median_height) <= seed_height_tolerance_)
            accepted_seeds.push_back(candidate);
    }
    if (accepted_seeds.size() < seed_min_cells_)
        return;

    // 初始化支撑面刷新状态
    std::vector<std::uint8_t> refreshed_support(
        terrain_grid_.size(),
        std::uint8_t{0U});
    std::vector<std::uint8_t> refreshed_seed(
        terrain_grid_.size(),
        std::uint8_t{0U});
    std::vector<float> refreshed_z(
        terrain_grid_.size(),
        std::numeric_limits<float>::quiet_NaN());

    // 初始化本轮传播队列，旧支撑面只负责显示保持，不参与本轮扩展。
    std::deque<std::size_t> queue;
    for (const auto &seed : accepted_seeds) {

        refreshed_support[seed.index] = 1U;
        refreshed_seed[seed.index] = 1U;
        refreshed_z[seed.index] = seed.z;
        queue.push_back(seed.index);
    }
    seed_count = accepted_seeds.size();
    support_count = seed_count;

    // 定义邻居偏移量和斜率切线
    constexpr int neighbor_offsets[8][2] = {
        {-1, -1}, {0, -1}, {1, -1},
        {-1,  0},          {1,  0},
        {-1,  1}, {0,  1}, {1,  1}
    };
    constexpr double kPi = 3.14159265358979323846;
    const double slope_tangent = std::tan(
        propagation_max_slope_deg_ * kPi / 180.0);
    // 遍历种子队列，传播支持，采用 BFS 算法
    while (!queue.empty()) {

        const std::size_t current_index = queue.front();
        queue.pop_front();
        const std::size_t current_x =
            current_index % terrain_grid_width_cells_;
        const std::size_t current_y =
            current_index / terrain_grid_width_cells_;
        const float current_z = refreshed_z[current_index];

        // 遍历邻居偏移量，传播支持
        for (const auto &offset : neighbor_offsets) {

            const auto next_x = static_cast<std::int64_t>(current_x) + offset[0];
            const auto next_y = static_cast<std::int64_t>(current_y) + offset[1];
            if (next_x < 0 || next_y < 0 ||
                next_x >= static_cast<std::int64_t>(terrain_grid_width_cells_) ||
                next_y >= static_cast<std::int64_t>(terrain_grid_height_cells_))
                continue;

            const std::size_t next_index =
                static_cast<std::size_t>(next_y) * terrain_grid_width_cells_ +
                static_cast<std::size_t>(next_x);
            const auto &next_cell = terrain_grid_[next_index];
            if (refreshed_support[next_index] != 0U)
                continue;

            const double distance = resolution_ * std::hypot(
                static_cast<double>(offset[0]),
                static_cast<double>(offset[1]));
            const float allowed_difference = static_cast<float>(std::min(
                max_ground_step_,
                distance * slope_tangent + propagation_height_tolerance_));
            float selected_z = 0.0F;
            if (!selectLayerNearHeight(
                    next_cell,
                    current_z,
                    allowed_difference,
                    selected_z))
                continue;

            refreshed_support[next_index] = 1U;
            refreshed_z[next_index] = selected_z;
            ++ support_count;
            queue.push_back(next_index);
        }
    }

    // 只刷新本轮重新确认的格子；其余旧结果按保持时间自然过期。
    for (std::size_t index = 0U; index < terrain_grid_.size(); ++ index) {

        if (refreshed_support[index] == 0U)
            continue;

        auto &cell = terrain_grid_[index];
        cell.support_valid = true;
        cell.support_seed = refreshed_seed[index] != 0U;
        cell.support_z = refreshed_z[index];
        cell.support_update_stamp_ns = odom.stamp_ns;
    }
}

std::size_t TerrainMappingNode::updateGroundFitsLocked() {

    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (auto &cell : terrain_grid_) {

        cell.ground_valid = false;
        cell.ground_z = nan;
        cell.ground_normal_x = nan;
        cell.ground_normal_y = nan;
        cell.ground_normal_z = nan;
        cell.slope_deg = nan;
        cell.plane_residual = nan;
        cell.ground_confidence = 0.0F;
    }

    std::size_t fitted_count = 0U;
    for (std::size_t index = 0U; index < terrain_grid_.size(); ++ index) {

        // 尝试拟合该单元格的地面平面
        if (terrain_grid_[index].support_valid &&
            fitGroundPlaneAtCellLocked(index))
            ++ fitted_count;
    }
    return fitted_count;
}

/**
 * @brief 尝试拟合指定单元格的地面平面
 * @param cell_index 单元格索引
 * @return 拟合成功返回 true，否则返回 false
 */
bool TerrainMappingNode::fitGroundPlaneAtCellLocked(
    const std::size_t cell_index
) {

    if (cell_index >= terrain_grid_.size() ||
        !terrain_grid_[cell_index].support_valid)
        return false;

    const std::size_t target_x = cell_index % terrain_grid_width_cells_;
    const std::size_t target_y = cell_index / terrain_grid_width_cells_;
    const double target_center_x = terrain_origin_x_ +
        (static_cast<double>(target_x) + 0.5) * resolution_;
    const double target_center_y = terrain_origin_y_ +
        (static_cast<double>(target_y) + 0.5) * resolution_;
    const auto radius_cells = static_cast<std::int64_t>(
        std::ceil(pca_radius_ / resolution_));
    const double radius_squared = pca_radius_ * pca_radius_;

    std::vector<Eigen::Vector3d> samples;
    samples.reserve(static_cast<std::size_t>(
        (2 * radius_cells + 1) * (2 * radius_cells + 1)));
    double min_sample_z = std::numeric_limits<double>::infinity();
    double max_sample_z = -std::numeric_limits<double>::infinity();
    // 遍历邻域内的所有点
    for (std::int64_t offset_y = -radius_cells;
         offset_y <= radius_cells;
         ++ offset_y
    ) {

        for (std::int64_t offset_x = -radius_cells;
             offset_x <= radius_cells;
             ++ offset_x
        ) {

            const auto grid_x = static_cast<std::int64_t>(target_x) + offset_x;
            const auto grid_y = static_cast<std::int64_t>(target_y) + offset_y;
            if (grid_x < 0 || grid_y < 0 ||
                grid_x >= static_cast<std::int64_t>(terrain_grid_width_cells_) ||
                grid_y >= static_cast<std::int64_t>(terrain_grid_height_cells_))
                continue;

            const double center_x = terrain_origin_x_ +
                (static_cast<double>(grid_x) + 0.5) * resolution_;
            const double center_y = terrain_origin_y_ +
                (static_cast<double>(grid_y) + 0.5) * resolution_;
            const double dx = center_x - target_center_x;
            const double dy = center_y - target_center_y;
            if (dx * dx + dy * dy > radius_squared + 1e-12) {

                // 超出邻域半径的点跳过，这是因为双层 for 表示的是一个方形区域
                continue;
            }

            const std::size_t index = static_cast<std::size_t>(grid_y) *
                terrain_grid_width_cells_ + static_cast<std::size_t>(grid_x);
            const auto &cell = terrain_grid_[index];
            // 无效的支持点跳过
            if (!cell.support_valid || !std::isfinite(cell.support_z))
                continue;

            samples.emplace_back(center_x, center_y, cell.support_z);

            min_sample_z = std::min(
                min_sample_z, static_cast<double>(cell.support_z));
            max_sample_z = std::max(
                max_sample_z, static_cast<double>(cell.support_z));
        }
    }
    if (samples.size() < pca_min_cells_)
        return false;

    constexpr double kPi = 3.14159265358979323846;
    const double max_height_span =
        2.0 * pca_radius_ * std::tan(propagation_max_slope_deg_ * kPi / 180.0) +
        2.0 * propagation_height_tolerance_; // 最大高度跨度
    if (!std::isfinite(min_sample_z) || !std::isfinite(max_sample_z) ||
        max_sample_z - min_sample_z > max_height_span)
        return false;

    // 计算质心
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const auto &sample : samples)
        centroid += sample;
    centroid /= static_cast<double>(samples.size());

    // 计算协方差矩阵
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto &sample : samples) {

        const Eigen::Vector3d centered = sample - centroid;
        covariance.noalias() += centered * centered.transpose();
    }
    covariance /= static_cast<double>(samples.size());

    // 计算特征值和特征向量
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success)
        return false;

    const Eigen::Vector3d eigenvalues = solver.eigenvalues();
    if (!eigenvalues.allFinite() || eigenvalues[1] <= 1e-8)
        return false;

    Eigen::Vector3d normal = solver.eigenvectors().col(0);
    if (!normal.allFinite())
        return false;
    if (normal.z() < 0.0)
        normal = -normal;
    if (normal.z() <= 1e-6)
        return false;

    // 计算残差
    const double residual = std::sqrt(std::max(0.0, eigenvalues[0]));
    if (!std::isfinite(residual) || residual > max_plane_residual_)
        return false;

    // 计算地面高度
    const double ground_z = centroid.z() -
        (normal.x() * (target_center_x - centroid.x()) +
         normal.y() * (target_center_y - centroid.y())) / normal.z();
    constexpr double kRadiansToDegrees = 180.0 / kPi;
    // 计算坡度
    const double slope_deg = std::atan2(
        std::hypot(normal.x(), normal.y()), normal.z()) * kRadiansToDegrees;
    if (!std::isfinite(ground_z) || !std::isfinite(slope_deg))
        return false;

    // 计算支持点数量得分
    const double count_score = std::min(
        1.0,
        static_cast<double>(samples.size()) /
            (2.0 * static_cast<double>(pca_min_cells_)));
    const double residual_score = std::max(
        0.0,
        1.0 - residual / max_plane_residual_);

    auto &cell = terrain_grid_[cell_index];
    cell.ground_valid = true;
    cell.ground_z = static_cast<float>(ground_z);
    // 存储地面法向量和坡度
    cell.ground_normal_x = static_cast<float>(normal.x());
    cell.ground_normal_y = static_cast<float>(normal.y());
    cell.ground_normal_z = static_cast<float>(normal.z());
    cell.slope_deg = static_cast<float>(slope_deg);
    cell.plane_residual = static_cast<float>(residual);
    cell.ground_confidence = static_cast<float>(count_score * residual_score);
    return true;
}

/**
 * @brief 计算点相对于地面的相对高度
 * @param point 点坐标
 * @param relative_height 输出的相对高度
 * @return 计算成功返回 true，否则返回 false
 */
bool TerrainMappingNode::computeRelativeGroundHeightLocked(
    const TerrainPoint &point,
    float &relative_height
) const {

    std::size_t point_cell_index = 0U;
    if (!worldToGridLocked(point.x, point.y, point_cell_index))
        return false;

    const std::size_t point_grid_x =
        point_cell_index % terrain_grid_width_cells_;
    const std::size_t point_grid_y =
        point_cell_index / terrain_grid_width_cells_;
    const auto radius_cells = static_cast<std::int64_t>(
        std::ceil(obstacle_ground_search_radius_ / resolution_));
    const double radius_squared =
        obstacle_ground_search_radius_ * obstacle_ground_search_radius_;

    bool found = false;
    double best_distance_squared = std::numeric_limits<double>::infinity();
    double best_height = 0.0;
    for (std::int64_t offset_y = -radius_cells;
         offset_y <= radius_cells;
         ++ offset_y) {

        for (std::int64_t offset_x = -radius_cells;
             offset_x <= radius_cells;
             ++ offset_x) {

            const auto grid_x =
                static_cast<std::int64_t>(point_grid_x) + offset_x;
            const auto grid_y =
                static_cast<std::int64_t>(point_grid_y) + offset_y;
            if (grid_x < 0 || grid_y < 0 ||
                grid_x >= static_cast<std::int64_t>(terrain_grid_width_cells_) ||
                grid_y >= static_cast<std::int64_t>(terrain_grid_height_cells_))
                continue;

            // 筛掉非圆内区域点
            const double distance_squared = resolution_ * resolution_ *
                static_cast<double>(offset_x * offset_x + offset_y * offset_y);
            if (distance_squared > radius_squared + 1e-12 ||
                distance_squared >= best_distance_squared)
                continue;

            const std::size_t index = static_cast<std::size_t>(grid_y) *
                terrain_grid_width_cells_ + static_cast<std::size_t>(grid_x);
            const auto &cell = terrain_grid_[index];
            if (!cell.ground_valid || !std::isfinite(cell.ground_z) ||
                !std::isfinite(cell.ground_normal_x) ||
                !std::isfinite(cell.ground_normal_y) ||
                !std::isfinite(cell.ground_normal_z))
                continue;

            const double normal_norm = std::sqrt(
                static_cast<double>(cell.ground_normal_x) *
                    cell.ground_normal_x +
                static_cast<double>(cell.ground_normal_y) *
                    cell.ground_normal_y +
                static_cast<double>(cell.ground_normal_z) *
                    cell.ground_normal_z);
            if (!std::isfinite(normal_norm) || normal_norm < 1e-6)
                continue;

            const double ground_x = terrain_origin_x_ +
                (static_cast<double>(grid_x) + 0.5) * resolution_;
            const double ground_y = terrain_origin_y_ +
                (static_cast<double>(grid_y) + 0.5) * resolution_;
            const double height = (
                static_cast<double>(cell.ground_normal_x) *
                    (point.x - ground_x) +
                static_cast<double>(cell.ground_normal_y) *
                    (point.y - ground_y) +
                static_cast<double>(cell.ground_normal_z) *
                    (point.z - cell.ground_z)) / normal_norm;
            if (!std::isfinite(height))
                continue;

            found = true;
            best_distance_squared = distance_squared;
            best_height = height;
        }
    }

    if (!found)
        return false;
    relative_height = static_cast<float>(best_height);
    return true;
}

/**
 * @brief 更新障碍物证据
 * @param point 障碍物点
 * @param stamp_ns 时间戳
 * @note 一个点要成为障碍物，需要满足：
 * - 相对地面高度大于最小地面高度
 * - 相对地面高度小于等于 h1 形态最大车体碰撞高度
 * - 能够找到附近的有效地面模型
 * 高度按形态分带累计：低带 (min_obstacle_height, h2]，高带 (h2, h1]。
 * 低带命中说明 h2 形态也会撞上；只有高带命中说明 h2 可从下方通过。
 */
void TerrainMappingNode::updateObstacleEvidenceLocked(
    const TerrainPoint &point,
    const std::int64_t stamp_ns
) {

    float relative_height = 0.0F;
    if (!computeRelativeGroundHeightLocked(point, relative_height) ||
        relative_height <= min_obstacle_height_ ||
        relative_height > robot_height_h1_)
        return;

    std::size_t cell_index = 0U;
    if (!worldToGridLocked(point.x, point.y, cell_index))
        return;

    auto &cell = terrain_grid_[cell_index];
    const bool invalid_stamp = cell.obstacle_update_stamp_ns < 0 ||
        stamp_ns < cell.obstacle_update_stamp_ns;
    const bool expired = !invalid_stamp &&
        stamp_ns - cell.obstacle_update_stamp_ns > obstacle_hold_time_ns_;
    if (invalid_stamp || expired) {
        cell.obstacle_low_count = 0U;
        cell.obstacle_high_count = 0U;
        cell.obstacle_max_height =
            std::numeric_limits<float>::quiet_NaN();
        cell.obstacle_max_z = std::numeric_limits<float>::quiet_NaN();
    }

    // 障碍物点计数，防止溢出
    if (relative_height <= robot_height_h2_) {
        if (cell.obstacle_low_count < std::numeric_limits<std::uint32_t>::max())
            ++cell.obstacle_low_count;
    } else {
        if (cell.obstacle_high_count < std::numeric_limits<std::uint32_t>::max())
            ++cell.obstacle_high_count;
    }
    // 更新障碍物最大高度
    if (!std::isfinite(cell.obstacle_max_height) ||
        relative_height > cell.obstacle_max_height) {
        cell.obstacle_max_height = relative_height;
        cell.obstacle_max_z = point.z;
    }
    cell.obstacle_update_stamp_ns = stamp_ns;
}

/**
 * @brief 过期障碍物证据
 * @param stamp_ns 时间戳
 * @note 障碍物点的更新时间戳超过障碍物保留时间，将被标记为无效。
 */
void TerrainMappingNode::expireObstacleEvidenceLocked(
    const std::int64_t stamp_ns
) {

    for (auto &cell : terrain_grid_) {

        if (cell.obstacle_update_stamp_ns < 0)
            continue;

        const bool invalid_stamp = stamp_ns < cell.obstacle_update_stamp_ns;
        const bool expired = !invalid_stamp &&
            stamp_ns - cell.obstacle_update_stamp_ns > obstacle_hold_time_ns_;
        if (!invalid_stamp && !expired)
            continue;

        cell.obstacle_low_count = 0U;
        cell.obstacle_high_count = 0U;
        cell.obstacle_max_height =
            std::numeric_limits<float>::quiet_NaN();
        cell.obstacle_max_z = std::numeric_limits<float>::quiet_NaN();
        cell.obstacle_update_stamp_ns = -1;
    }
}

// 从单格 Z 层中选取局部地面上方最近的稳定占用层。
void TerrainMappingNode::updateCeilingCandidate(TerrainCell &cell) const {

    const float nan = std::numeric_limits<float>::quiet_NaN();
    cell.ceiling_valid = false;
    cell.ceiling_z = nan;
    cell.clearance = nan;

    if (!cell.ground_valid || !std::isfinite(cell.ground_z) ||
        !std::isfinite(cell.ground_normal_z))
        return;

    // 计算地面法向量的范数
    const double normal_norm = std::sqrt(
        static_cast<double>(cell.ground_normal_x) * cell.ground_normal_x +
        static_cast<double>(cell.ground_normal_y) * cell.ground_normal_y +
        static_cast<double>(cell.ground_normal_z) * cell.ground_normal_z);
    if (!std::isfinite(normal_norm) || normal_norm < 1e-6)
        return;

    float nearest_height = std::numeric_limits<float>::infinity();
    float nearest_z = nan;
    for (std::size_t index = 0U; index < cell.z_layer_count; ++index) {

        const auto &layer = cell.z_layers[index];
        if (layer.point_count < ceiling_min_points_ ||
            !std::isfinite(layer.center_z) ||
            !std::isfinite(layer.min_z))
            continue;

        // ground_z 与 Z 层都位于该格中心，XY 项在此近似中相消。
        // 顶部层可能有明显厚度，净空应从该层的最低点计算，避免使用
        // center_z 高估地面到顶部的距离。center_z 仍仅用于层的统计和合并。
        // 这里是 P 点到平面（Q 是平面上一点）距离公式：
        // distance = |n · (P - Q)| / ‖n‖。
        const float relative_height = static_cast<float>(
            static_cast<double>(cell.ground_normal_z) *
            (layer.min_z - cell.ground_z) / normal_norm);
        if (!std::isfinite(relative_height) ||
            relative_height <= min_obstacle_height_ ||
            relative_height >= nearest_height)
            continue;

        nearest_height = relative_height;
        nearest_z = layer.min_z;
    }

    if (!std::isfinite(nearest_height))
        return;

    // 找到最近的高度和 Z 层，标记为顶部覆盖层
    cell.ceiling_valid = true;
    cell.ceiling_z = nearest_z;
    cell.clearance = nearest_height;
}

void TerrainMappingNode::updateCeilingCandidatesLocked() {

    for (auto &cell : terrain_grid_)
        updateCeilingCandidate(cell);
}

double TerrainMappingNode::formCollisionHeight(const RobotForm form) const {

    return form == RobotForm::kH2 ? robot_height_h2_ : robot_height_h1_;
}

// 低带命中对两种形态都致命；高带命中只有高形态会撞上。
bool TerrainMappingNode::obstacleValidForForm(
    const TerrainCell &cell,
    const RobotForm form
) const {

    const std::uint32_t count = form == RobotForm::kH2
        ? cell.obstacle_low_count
        : cell.obstacle_low_count + cell.obstacle_high_count;
    return count >= min_obstacle_points_;
}

bool TerrainMappingNode::coveredTraversableForForm(
    const TerrainCell &cell,
    const RobotForm form
) const {

    constexpr double kClearanceEpsilon = 1e-6;
    return cell.ceiling_valid && std::isfinite(cell.clearance) &&
        !obstacleValidForForm(cell, form) &&
        static_cast<double>(cell.clearance) >
            formCollisionHeight(form) + clearance_margin_ + kClearanceEpsilon;
}

// 将单格的地面、坡度和障碍结果合成为 OccupancyGrid 代价。
// 障碍与净空判定按给定形态取碰撞高度。
std::int8_t TerrainMappingNode::computeTraversabilityCost(
    const TerrainCell &cell,
    const RobotForm form
) const {

    if (obstacleValidForForm(cell, form))
        return 100;
    if (!cell.ground_valid || !std::isfinite(cell.slope_deg))
        return -1;
    if (cell.slope_deg >= lethal_slope_deg_)
        return 100;
    if (cell.slope_deg <= preferred_slope_deg_)
        return 0;

    const double ratio = std::clamp(
        (static_cast<double>(cell.slope_deg) - preferred_slope_deg_) /
            (lethal_slope_deg_ - preferred_slope_deg_),
        0.0,
        1.0);
    const long cost = std::clamp(
        std::lround(ratio * ratio * 99.0),
        1L,
        99L);
    return static_cast<std::int8_t>(cost);
}

// 净空越低显示代价越高；没有稳定顶部命中时保持 unknown。
std::int8_t TerrainMappingNode::computeClearanceMapValue(
    const TerrainCell &cell
) const {

    if (obstacleValidForForm(cell, robot_form_))
        return 100;
    if (!cell.ground_valid || !cell.ceiling_valid ||
        !std::isfinite(cell.clearance))
        return -1;

    const double normalized_clearance = std::clamp(
        static_cast<double>(cell.clearance) /
            clearance_visualization_max_height_,
        0.0,
        1.0);
    return static_cast<std::int8_t>(
        std::lround((1.0 - normalized_clearance) * 100.0));
}

// 调试编码（h2 最宽松视角）：-1 unknown、0 未见稳定顶部、50 覆盖可通行
// 候选、100 不可通行。区域和洞口特征与该视角一致。
std::int8_t TerrainMappingNode::computeCoveredMapValue(
    const TerrainCell &cell
) const {

    if (cell.lethal_poisoned)
        return 100;
    if (obstacleValidForForm(cell, RobotForm::kH2))
        return 100;
    if (!cell.ground_valid)
        return -1;
    if (!cell.ceiling_valid)
        return 0;
    if (!std::isfinite(cell.clearance))
        return -1;
    constexpr double kClearanceEpsilon = 1e-6;
    if (static_cast<double>(cell.clearance) <=
        robot_height_h2_ + clearance_margin_ + kClearanceEpsilon)
        return 100;
    return 50;
}

// 规划用代价：坡度/障碍 + 净空。当前形态视角供局部规划，h2 最宽松视角
// 供全局规划（保证机器人会走向洞口，由形态切换完成实际通过）。
std::int8_t TerrainMappingNode::computeNavCost(
    const TerrainCell &cell
) const {

    return computeNavCost(cell, robot_form_);
}

std::int8_t TerrainMappingNode::computeNavCostPermissive(
    const TerrainCell &cell
) const {

    return computeNavCost(cell, RobotForm::kH2);
}

std::int8_t TerrainMappingNode::computeNavCost(
    const TerrainCell &cell,
    const RobotForm form
) const {

    if (cell.lethal_poisoned)
        return 100;
    const std::int8_t cost = computeTraversabilityCost(cell, form);
    if (cost < 0 || cost == 100)
        return cost;
    if (cell.ceiling_valid && !coveredTraversableForForm(cell, form))
        return 100;
    return cost;
}

// 把「净空不足（h2 也过不去）」的覆盖格向没有顶部观测的格扩散。
// 顶部结构在平面上连续，观测缝隙大概率在同一个低顶之下；未证伪的自由
// 空间按致命处理，避免规划器把观测不清的低洞当平地。高隧洞的扩散源是
// 可通行格而不是致命格，不受影响。
void TerrainMappingNode::updateLethalDilationLocked() {

    if (terrain_grid_.empty())
        return;
    if (covered_lethal_dilation_cells_ == 0U) {

        for (auto &cell : terrain_grid_)
            cell.lethal_poisoned = false;
        return;
    }

    constexpr int kDx8[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    constexpr int kDy8[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    constexpr double kClearanceEpsilon = 1e-6;

    // 毒化源：观测到稳定顶部、但最宽松形态也过不去的覆盖格。
    // 普通障碍格（墙体等）不作为源，正常贴墙自由空间不该被吃掉。
    std::vector<char> reach(terrain_grid_.size(), 0);
    for (std::size_t index = 0U; index < terrain_grid_.size(); ++index) {

        const auto &cell = terrain_grid_[index];
        reach[index] = cell.ceiling_valid && std::isfinite(cell.clearance) &&
            static_cast<double>(cell.clearance) <=
                robot_height_h2_ + clearance_margin_ + kClearanceEpsilon;
    }

    for (std::size_t step = 0U;
         step < covered_lethal_dilation_cells_;
         ++step) {

        const auto previous = reach;
        for (std::size_t index = 0U; index < previous.size(); ++index) {

            if (!previous[index])
                continue;
            for (int neighbor = 0; neighbor < 8; ++neighbor) {

                std::size_t next_index = 0U;
                if (!offsetIndexLocked(
                        index,
                        kDx8[neighbor],
                        kDy8[neighbor],
                        next_index))
                    continue;
                reach[next_index] = 1;
            }
        }
    }

    // 只有本身没有顶部观测的格被毒化；有顶格由各自的净空规则裁决。
    for (std::size_t index = 0U; index < terrain_grid_.size(); ++index)
        terrain_grid_[index].lethal_poisoned =
            reach[index] != 0 && !terrain_grid_[index].ceiling_valid;
}

bool TerrainMappingNode::indexToGridLocked(
    const std::size_t index,
    std::size_t &grid_x,
    std::size_t &grid_y
) const {

    if (terrain_grid_width_cells_ == 0U || index >= terrain_grid_.size())
        return false;
    grid_x = index % terrain_grid_width_cells_;
    grid_y = index / terrain_grid_width_cells_;
    return true;
}

bool TerrainMappingNode::offsetIndexLocked(
    const std::size_t index,
    const int dx,
    const int dy,
    std::size_t &neighbor_index
) const {

    std::size_t grid_x = 0U;
    std::size_t grid_y = 0U;
    if (!indexToGridLocked(index, grid_x, grid_y))
        return false;
    const auto next_x = static_cast<std::int64_t>(grid_x) + dx;
    const auto next_y = static_cast<std::int64_t>(grid_y) + dy;
    if (next_x < 0 || next_y < 0 ||
        next_x >= static_cast<std::int64_t>(terrain_grid_width_cells_) ||
        next_y >= static_cast<std::int64_t>(terrain_grid_height_cells_))
        return false;
    neighbor_index =
        static_cast<std::size_t>(next_y) * terrain_grid_width_cells_ +
        static_cast<std::size_t>(next_x);
    return true;
}

void TerrainMappingNode::cellCenterLocked(
    const std::size_t index,
    double &x,
    double &y
) const {

    std::size_t grid_x = 0U;
    std::size_t grid_y = 0U;
    if (!indexToGridLocked(index, grid_x, grid_y)) {
        x = 0.0;
        y = 0.0;
        return;
    }
    x = terrain_origin_x_ +
        (static_cast<double>(grid_x) + 0.5) * resolution_;
    y = terrain_origin_y_ +
        (static_cast<double>(grid_y) + 0.5) * resolution_;
}

// 开放地面按 h2 最宽松视角判定：特征提取（洞口交界）不随当前形态变化，
// 否则 h1 形态下会丢失 h2-only 洞口，过洞监视节点无从感知。
bool TerrainMappingNode::isOpenGroundCell(const TerrainCell &cell) const {

    return cell.ground_valid && !cell.ceiling_valid &&
        !cell.lethal_poisoned && !obstacleValidForForm(cell, RobotForm::kH2);
}

/**
 * @brief 匹配或分配特征ID。
 * @param x 特征的x坐标。
 * @param y 特征的y坐标。
 * @param previous 之前跟踪的特征列表。
 * @param used 用于标记已使用特征的列表。
 * @return 匹配或分配的特征ID。
 */
std::uint32_t TerrainMappingNode::matchOrAllocateFeatureId(
    const double x,
    const double y,
    const std::vector<TrackedFeature> &previous,
    std::vector<char> &used
) {

    int best_index = -1;
    double best_distance_sq =
        feature_track_distance_ * feature_track_distance_;
    for (std::size_t index = 0U; index < previous.size(); ++ index) {

        if (index < used.size() && used[index])
            continue;
        const double dx = previous[index].x - x;
        const double dy = previous[index].y - y;
        const double distance_sq = dx * dx + dy * dy;
        if (distance_sq > best_distance_sq)
            continue;
        best_distance_sq = distance_sq;
        best_index = static_cast<int>(index);
    }
    if (best_index >= 0) {

        if (static_cast<std::size_t>(best_index) < used.size())
            used[static_cast<std::size_t>(best_index)] = 1;
        return previous[static_cast<std::size_t>(best_index)].id;
    }
    return next_feature_id_++;
}

void TerrainMappingNode::resetCoveredFeatureTrackingLocked() {

    extracted_regions_.clear();
    extracted_portals_.clear();
    tracked_regions_.clear();
    tracked_portals_.clear();
    next_feature_id_ = 1U;
}

// 更新覆盖特征。
void TerrainMappingNode::updateCoveredFeaturesLocked() {

    extracted_regions_.clear();
    extracted_portals_.clear();
    if (!terrain_grid_initialized_ || terrain_grid_.empty() ||
        terrain_grid_width_cells_ == 0U)
        return;

    constexpr int kDx8[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    constexpr int kDy8[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    constexpr int kDx4[4] = {1, 0, -1, 0};
    constexpr int kDy4[4] = {0, 1, 0, -1};

    const double min_area = min_covered_region_area_ > 0.0
        ? min_covered_region_area_
        : robot_footprint_width_ * robot_footprint_width_;
    const auto min_region_cells = static_cast<std::size_t>(std::max(
        1.0,
        std::ceil(min_area / (resolution_ * resolution_))));

    std::vector<int> region_labels(terrain_grid_.size(), -1);
    std::vector<std::vector<std::size_t>> region_cells;
    for (std::size_t seed = 0U; seed < terrain_grid_.size(); ++ seed) {

        if (region_labels[seed] != -1 ||
            !coveredTraversableForForm(terrain_grid_[seed], RobotForm::kH2))
            continue;

        // BFS 遍历连通区域，计算连通块，若面积足够大则记录
        std::vector<std::size_t> component;
        std::queue<std::size_t> pending;
        region_labels[seed] = static_cast<int>(region_cells.size());
        pending.push(seed);
        while (!pending.empty()) {

            const std::size_t current = pending.front();
            pending.pop();
            component.push_back(current);
            for (int neighbor = 0; neighbor < 8; ++neighbor) {

                std::size_t next_index = 0U;
                if (!offsetIndexLocked(
                        current,
                        kDx8[neighbor],
                        kDy8[neighbor],
                        next_index))
                    continue;
                if (region_labels[next_index] != -1 ||
                    !coveredTraversableForForm(
                        terrain_grid_[next_index],
                        RobotForm::kH2))
                    continue;
                region_labels[next_index] =
                    static_cast<int>(region_cells.size());
                pending.push(next_index);
            }
        }
        // 若连通块面积不足，则标记为无效；但 h1 也过不去的连通域是被迫
        // 切换形态的点位（薄门槛、窄洞），必须保留可见，豁免最小面积。
        if (component.size() < min_region_cells) {

            double component_min_clearance =
                std::numeric_limits<double>::infinity();
            for (const auto cell_index : component) {

                if (std::isfinite(terrain_grid_[cell_index].clearance))
                    component_min_clearance = std::min(
                        component_min_clearance,
                        static_cast<double>(
                            terrain_grid_[cell_index].clearance));
            }
            const bool h1_blocked =
                std::isfinite(component_min_clearance) &&
                component_min_clearance <
                    robot_height_h1_ + clearance_margin_;
            if (!h1_blocked) {

                for (const auto cell_index : component)
                    region_labels[cell_index] = -2;
                continue;
            }
        }
        region_cells.push_back(std::move(component));
    }

    struct PendingRegion {
        std::vector<std::size_t> cells;
        double x{0.0};
        double y{0.0};
        double z{0.0};
        double area{0.0};
        float min_clearance{std::numeric_limits<float>::infinity()};
    };
    struct PendingPortal {
        std::size_t region_index{0U};
        std::vector<std::size_t> cells;
        double x{0.0};
        double y{0.0};
        double z{0.0};
        double yaw{0.0};
        double width{0.0};
        float confidence{0.0F};
    };

    // 计算连通块的信息
    std::vector<PendingRegion> pending_regions;
    pending_regions.reserve(region_cells.size());
    for (const auto &cells : region_cells) {

        PendingRegion region;
        region.cells = cells;
        double z_sum = 0.0;
        std::size_t z_count = 0U;
        for (const auto cell_index : cells) {

            double x = 0.0;
            double y = 0.0;
            cellCenterLocked(cell_index, x, y);
            region.x += x;
            region.y += y;
            if (terrain_grid_[cell_index].ground_valid &&
                std::isfinite(terrain_grid_[cell_index].ground_z)) {

                z_sum += static_cast<double>(
                    terrain_grid_[cell_index].ground_z);
                ++ z_count;
            }
            if (std::isfinite(terrain_grid_[cell_index].clearance))
                region.min_clearance = std::min(
                    region.min_clearance,
                    terrain_grid_[cell_index].clearance);
        }
        const auto count = static_cast<double>(cells.size());
        region.x /= count;
        region.y /= count;
        region.z = z_count > 0U ? z_sum / static_cast<double>(z_count) : 0.0;
        region.area = count * resolution_ * resolution_;
        if (!std::isfinite(region.min_clearance))
            region.min_clearance = 0.0F;
        pending_regions.push_back(std::move(region));
    }

    // 在每个 covered region 上提取 portal（从露天地面进入覆盖区域的入口）。
    // TerrainPortal.pose +x 指向从露天侧进入区域内部。
    std::vector<PendingPortal> pending_portals;
    for (std::size_t region_index = 0U;
         region_index < pending_regions.size();
         ++ region_index) {

        const auto &region = pending_regions[region_index];

        // 1) 找边界候选格：region 内且 4 邻域存在 isOpenGroundCell（无顶、有地、非障碍）。
        std::vector<std::size_t> portal_candidates;
        portal_candidates.reserve(region.cells.size());
        for (const auto cell_index : region.cells) {

            bool touches_open = false;
            for (int neighbor = 0; neighbor < 4; ++ neighbor) {

                std::size_t next_index = 0U;
                if (!offsetIndexLocked(
                        cell_index,
                        kDx4[neighbor],
                        kDy4[neighbor],
                        next_index))
                    continue;
                if (isOpenGroundCell(terrain_grid_[next_index])) {

                    touches_open = true;
                    break;
                }
            }
            if (touches_open)
                portal_candidates.push_back(cell_index);
        }

        // 2) 8 邻域 BFS 把相邻候选格合并为一个 portal 簇（同一 region 可有多个入口）。
        std::vector<char> is_portal_seed(terrain_grid_.size(), 0);
        for (const auto cell_index : portal_candidates)
            is_portal_seed[cell_index] = 1;
        std::vector<char> portal_visited(terrain_grid_.size(), 0);
        for (const auto seed : portal_candidates) {

            if (portal_visited[seed])
                continue;
            std::vector<std::size_t> cluster;
            std::queue<std::size_t> pending;
            portal_visited[seed] = 1;
            pending.push(seed);
            while (!pending.empty()) {

                const std::size_t current = pending.front();
                pending.pop();
                cluster.push_back(current);
                for (int neighbor = 0; neighbor < 8; ++neighbor) {

                    std::size_t next_index = 0U;
                    if (!offsetIndexLocked(
                            current,
                            kDx8[neighbor],
                            kDy8[neighbor],
                            next_index))
                        continue;
                    if (portal_visited[next_index] || !is_portal_seed[next_index])
                        continue;
                    portal_visited[next_index] = 1;
                    pending.push(next_index);
                }
            }

            // 以给定 cells 和 yaw 生成 portal：质心、垂直于 yaw 的开口
            // 宽度、置信度；宽度不足车宽时丢弃。
            const auto emit_portal = [&](
                const std::vector<std::size_t> &emit_cells,
                const double yaw
            ) {
                if (emit_cells.empty())
                    return;
                PendingPortal portal;
                portal.region_index = region_index;
                portal.cells = emit_cells;
                double x_sum = 0.0;
                double y_sum = 0.0;
                double z_sum = 0.0;
                std::size_t z_count = 0U;
                for (const auto cell_index : emit_cells) {

                    double x = 0.0;
                    double y = 0.0;
                    cellCenterLocked(cell_index, x, y);
                    x_sum += x;
                    y_sum += y;
                    if (terrain_grid_[cell_index].ground_valid &&
                        std::isfinite(terrain_grid_[cell_index].ground_z)) {

                        z_sum += static_cast<double>(
                            terrain_grid_[cell_index].ground_z);
                        ++ z_count;
                    }
                }
                const auto count = static_cast<double>(emit_cells.size());
                portal.x = x_sum / count;
                portal.y = y_sum / count;
                portal.z = z_count > 0U
                    ? z_sum / static_cast<double>(z_count)
                    : region.z;
                portal.yaw = yaw;
                // 在垂直于 yaw 的方向上投影 cells，得 portal 开口宽度。
                const double perp_x = -std::sin(yaw);
                const double perp_y = std::cos(yaw);
                double min_proj = std::numeric_limits<double>::infinity();
                double max_proj = -std::numeric_limits<double>::infinity();
                for (const auto cell_index : emit_cells) {

                    double x = 0.0;
                    double y = 0.0;
                    cellCenterLocked(cell_index, x, y);
                    const double proj = (x - portal.x) * perp_x +
                        (y - portal.y) * perp_y;
                    min_proj = std::min(min_proj, proj);
                    max_proj = std::max(max_proj, proj);
                }
                portal.width = max_proj - min_proj + resolution_;
                // 过滤窄于 robot footprint 的入口；confidence 随开口宽度增大。
                if (portal.width + 1e-6 < robot_footprint_width_)
                    return;
                portal.confidence = static_cast<float>(std::clamp(
                    portal.width / (robot_footprint_width_ + 2.0 * resolution_),
                    0.0,
                    1.0));
                pending_portals.push_back(std::move(portal));
            };

            // 3) 计算 portal 位姿：从露天侧指向区域内部的净航向。
            double heading_x = 0.0;
            double heading_y = 0.0;
            for (const auto cell_index : cluster) {

                double x = 0.0;
                double y = 0.0;
                cellCenterLocked(cell_index, x, y);
                // 对每个邻接露天格累加 (portal格 - 露天格)，平均后得进入方向。
                for (int neighbor = 0; neighbor < 4; ++neighbor) {

                    std::size_t next_index = 0U;
                    if (!offsetIndexLocked(
                            cell_index,
                            kDx4[neighbor],
                            kDy4[neighbor],
                            next_index))
                        continue;
                    if (!isOpenGroundCell(terrain_grid_[next_index]))
                        continue;
                    double open_x = 0.0;
                    double open_y = 0.0;
                    cellCenterLocked(next_index, open_x, open_y);
                    heading_x += x - open_x;
                    heading_y += y - open_y;
                }
            }
            const double heading_norm = std::hypot(heading_x, heading_y);
            if (heading_norm >= 1e-6) {

                emit_portal(
                    cluster,
                    std::atan2(heading_y, heading_x));
                continue;
            }

            // 对称薄条（门槛）：两侧都是露天，净航向抵消。按「露天侧在
            // -d」向四个方向拆分，每个方向的连通子簇出独立 portal，
            // +x 仍保持指向覆盖内部的语义。
            constexpr int kPortalDirs[4][2] = {
                {1, 0}, {-1, 0}, {0, 1}, {0, -1}};
            for (const auto &dir : kPortalDirs) {

                std::vector<char> in_set(terrain_grid_.size(), 0);
                // 筛选进洞方向的反方向非露天的 cluster
                for (const auto cell_index : cluster) {

                    std::size_t open_index = 0U;
                    if (!offsetIndexLocked(
                            cell_index,
                            -dir[0],
                            -dir[1],
                            open_index))
                        continue;
                    if (!isOpenGroundCell(terrain_grid_[open_index]))
                        continue;
                    in_set[cell_index] = 1;
                }
                // BFS 把整个 Portal（薄门槛下） 拆成几个联通子 cluster
                for (const auto seed : cluster) {

                    if (!in_set[seed])
                        continue;
                    std::vector<std::size_t> subcluster;
                    std::queue<std::size_t> pending;
                    in_set[seed] = 0;
                    pending.push(seed);
                    while (!pending.empty()) {

                        const std::size_t current = pending.front();
                        pending.pop();
                        subcluster.push_back(current);
                        for (int neighbor = 0; neighbor < 8; ++neighbor) {

                            std::size_t next_index = 0U;
                            if (!offsetIndexLocked(
                                    current,
                                    kDx8[neighbor],
                                    kDy8[neighbor],
                                    next_index))
                                continue;
                            if (!in_set[next_index])
                                continue;
                            in_set[next_index] = 0;
                            pending.push(next_index);
                        }
                    }
                    emit_portal(
                        subcluster,
                        std::atan2(
                            static_cast<double>(dir[1]),
                            static_cast<double>(dir[0])));
                }
            }
        }
    }

    const auto previous_regions = tracked_regions_;
    const auto previous_portals = tracked_portals_;
    std::vector<char> used_regions(previous_regions.size(), 0);
    std::vector<char> used_portals(previous_portals.size(), 0);
    tracked_regions_.clear();
    tracked_portals_.clear();
    extracted_regions_.reserve(pending_regions.size());
    extracted_portals_.reserve(pending_portals.size());

    // 为每个待处理区域分配一个特征 ID。
    // 车体自体过滤会清空脚下及邻域格子，robot_inside 改查车体周边
    // （过滤半径 + 一格余量）内是否有本区域的覆盖格。
    const int robot_search_cells = static_cast<int>(std::ceil(
        (self_filter_radius_ + resolution_) / resolution_));
    std::size_t robot_cell = 0U;
    const bool robot_on_grid =
        worldToGridLocked(last_robot_x_, last_robot_y_, robot_cell);

    std::vector<std::uint32_t> region_ids(pending_regions.size(), 0U);
    for (std::size_t index = 0U; index < pending_regions.size(); ++index) {

        ExtractedCoveredRegion region;
        region.x = pending_regions[index].x;
        region.y = pending_regions[index].y;
        region.z = pending_regions[index].z;
        region.area = pending_regions[index].area;
        region.min_clearance = pending_regions[index].min_clearance;
        region.cells = pending_regions[index].cells;
        region.robot_inside = false;
        if (robot_on_grid) {

            for (int dy = -robot_search_cells;
                 dy <= robot_search_cells && !region.robot_inside;
                 ++dy) {

                for (int dx = -robot_search_cells;
                     dx <= robot_search_cells && !region.robot_inside;
                     ++dx) {

                    std::size_t neighbor_index = 0U;
                    if (!offsetIndexLocked(
                            robot_cell, dx, dy, neighbor_index))
                        continue;
                    // 检查邻居是否属于本区域
                    if (region_labels[neighbor_index] ==
                        static_cast<int>(index))
                        region.robot_inside = true;
                }
            }
        }
        region.id = matchOrAllocateFeatureId(
            region.x,
            region.y,
            previous_regions,
            used_regions);
        region_ids[index] = region.id;
        tracked_regions_.push_back({region.id, region.x, region.y});
        extracted_regions_.push_back(std::move(region));
    }

    // 为每个待处理门户分配一个特征 ID。
    for (auto &pending : pending_portals) {

        ExtractedPortal portal;
        portal.region_id = region_ids[pending.region_index];
        portal.x = pending.x;
        portal.y = pending.y;
        portal.z = pending.z;
        portal.yaw = pending.yaw;
        portal.width = pending.width;
        portal.confidence = pending.confidence;
        portal.id = matchOrAllocateFeatureId(
            portal.x,
            portal.y,
            previous_portals,
            used_portals);
        tracked_portals_.push_back({portal.id, portal.x, portal.y});
        extracted_regions_[pending.region_index].portal_ids.push_back(
            portal.id);
        extracted_portals_.push_back(std::move(portal));
    }
}

void TerrainMappingNode::fillCoveredKeepoutLocked(
    std::vector<std::int8_t> &data
) const {

    data.assign(
        terrain_grid_.size(),
        static_cast<std::int8_t>(-1));
    if (!terrain_grid_initialized_ || terrain_grid_.empty())
        return;

    bool keepout_enabled = covered_keepout_enable_;
    try {

        keepout_enabled =
            get_parameter("covered_keepout_enable").get_value<bool>();
    } catch (const rclcpp::exceptions::ParameterNotDeclaredException &) {

        keepout_enabled = covered_keepout_enable_;
    }

    // 生成 /terrain/covered_keepout 地图，用于调整路径规划对隧洞内的规划，使其只能从 portal 进入
    std::vector<char> mask(terrain_grid_.size(), 0);
    if (keepout_enabled) {

        for (std::size_t index = 0U; index < terrain_grid_.size(); ++ index) {

            if (coveredTraversableForForm(
                    terrain_grid_[index], RobotForm::kH2))
                mask[index] = 1;
        }
        std::vector<char> dilated = mask;
        constexpr int kDx8[8] = {1, 1, 0, -1, -1, -1, 0, 1};
        constexpr int kDy8[8] = {0, 1, 1, 1, 0, -1, -1, -1};
        // 膨胀
        for (std::size_t step = 0U;
             step < covered_keepout_inflation_cells_;
             ++ step) {

            const auto previous = dilated;
            for (std::size_t index = 0U; index < previous.size(); ++index) {

                if (!previous[index])
                    continue;
                for (int neighbor = 0; neighbor < 8; ++neighbor) {

                    std::size_t next_index = 0U;
                    if (!offsetIndexLocked(
                            index,
                            kDx8[neighbor],
                            kDy8[neighbor],
                            next_index))
                        continue;
                    dilated[next_index] = 1;
                }
            }
        }
        mask = std::move(dilated);
    }

    for (std::size_t index = 0U; index < terrain_grid_.size(); ++ index) {

        if (mask[index]) {

            data[index] = 100;
            continue;
        }
        if (terrain_grid_[index].ground_valid)
            data[index] = 0;
    }
}

void TerrainMappingNode::initializeOccupancyGridLocked(
    nav_msgs::msg::OccupancyGrid &grid,
    const std_msgs::msg::Header &source_header
) const {

    grid.header = source_header;
    grid.header.frame_id = odom_frame_;
    grid.info.resolution = static_cast<float>(resolution_);
    grid.info.width = static_cast<std::uint32_t>(terrain_grid_width_cells_);
    grid.info.height = static_cast<std::uint32_t>(terrain_grid_height_cells_);
    grid.info.origin.position.x = terrain_origin_x_;
    grid.info.origin.position.y = terrain_origin_y_;
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign(
        terrain_grid_.size(),
        static_cast<std::int8_t>(-1));
}

// 填充滚动栅格地图
bool TerrainMappingNode::fillTerrainGridLocked(
    nav_msgs::msg::OccupancyGrid &grid,
    const std_msgs::msg::Header &source_header,
    const std::function<std::int8_t(const TerrainCell &)> &value_at
) const {

    if (!terrain_grid_initialized_)
        return false;
    initializeOccupancyGridLocked(grid, source_header);
    for (std::size_t index = 0U; index < terrain_grid_.size(); ++index)
        grid.data[index] = value_at(terrain_grid_[index]);
    return true;
}

namespace {

geometry_msgs::msg::Quaternion yawToQuaternion(const double yaw) {

    geometry_msgs::msg::Quaternion orientation;
    orientation.z = std::sin(yaw * 0.5);
    orientation.w = std::cos(yaw * 0.5);
    return orientation;
}

}  // namespace

void TerrainMappingNode::publishTerrainFeatures(
    const CloudMsg &source_cloud
) {

    if (!publish_terrain_features_ || !features_publisher_)
        return;

    small_point_lio_interfaces::msg::TerrainFeatures message;
    message.header = source_cloud.header;
    message.header.frame_id = odom_frame_;
    message.regions.reserve(extracted_regions_.size());
    message.portals.reserve(extracted_portals_.size());
    for (const auto &region : extracted_regions_) {

        small_point_lio_interfaces::msg::TerrainCoveredRegion item;
        item.id = region.id;
        item.centroid.x = region.x;
        item.centroid.y = region.y;
        item.centroid.z = region.z;
        item.area = static_cast<float>(region.area);
        item.portal_ids = region.portal_ids;
        item.min_clearance = region.min_clearance;
        item.robot_inside = region.robot_inside;
        message.regions.push_back(std::move(item));
    }
    for (const auto &portal : extracted_portals_) {

        small_point_lio_interfaces::msg::TerrainPortal item;
        item.id = portal.id;
        item.pose.header = message.header;
        item.pose.pose.position.x = portal.x;
        item.pose.pose.position.y = portal.y;
        item.pose.pose.position.z = portal.z;
        item.pose.pose.orientation = yawToQuaternion(portal.yaw);
        item.width = static_cast<float>(portal.width);
        item.region_id = portal.region_id;
        item.confidence = portal.confidence;
        message.portals.push_back(std::move(item));
    }
    features_publisher_->publish(message);
}

void TerrainMappingNode::publishFeatureMarkers(
    const CloudMsg &source_cloud
) {

    if (!publish_feature_markers_ || !feature_marker_publisher_)
        return;

    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.header = source_cloud.header;
    clear.header.frame_id = odom_frame_;
    clear.ns = "terrain_features";
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);

    for (const auto &region : extracted_regions_) {

        visualization_msgs::msg::Marker marker;
        marker.header = clear.header;
        marker.ns = "terrain_covered_regions";
        marker.id = static_cast<int>(region.id);
        marker.type = visualization_msgs::msg::Marker::SPHERE;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = region.x;
        marker.pose.position.y = region.y;
        marker.pose.position.z = region.z + 0.15;
        marker.pose.orientation.w = 1.0;
        const double scale = std::max(0.20, std::sqrt(region.area) * 0.25);
        marker.scale.x = scale;
        marker.scale.y = scale;
        marker.scale.z = 0.12;
        marker.color.r = 0.2F;
        marker.color.g = 0.6F;
        marker.color.b = 1.0F;
        marker.color.a = 0.8F;
        array.markers.push_back(marker);
    }
    for (const auto &portal : extracted_portals_) {

        visualization_msgs::msg::Marker arrow;
        arrow.header = clear.header;
        arrow.ns = "terrain_portals";
        arrow.id = static_cast<int>(portal.id);
        arrow.type = visualization_msgs::msg::Marker::ARROW;
        arrow.action = visualization_msgs::msg::Marker::ADD;
        arrow.pose.position.x = portal.x;
        arrow.pose.position.y = portal.y;
        arrow.pose.position.z = portal.z + 0.20;
        arrow.pose.orientation = yawToQuaternion(portal.yaw);
        arrow.scale.x = std::max(0.40, portal.width * 0.5);
        arrow.scale.y = 0.08;
        arrow.scale.z = 0.08;
        arrow.color.r = 1.0F;
        arrow.color.g = 0.55F;
        arrow.color.b = 0.1F;
        arrow.color.a = 1.0F;
        array.markers.push_back(arrow);

        visualization_msgs::msg::Marker label;
        label.header = clear.header;
        label.ns = "terrain_portal_labels";
        label.id = static_cast<int>(portal.id);
        label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        label.action = visualization_msgs::msg::Marker::ADD;
        label.pose.position.x = portal.x;
        label.pose.position.y = portal.y;
        label.pose.position.z = portal.z + 0.45;
        label.pose.orientation.w = 1.0;
        label.scale.z = 0.18;
        label.color.r = 1.0F;
        label.color.g = 1.0F;
        label.color.b = 1.0F;
        label.color.a = 1.0F;
        label.text = "portal " + std::to_string(portal.id);
        array.markers.push_back(label);
    }
    feature_marker_publisher_->publish(array);
}

void TerrainMappingNode::publishInitialGroundPlane(
    const CloudMsg &source_cloud
) {

    if (!publish_initial_ground_plane_ || !initial_ground_plane_publisher_)
        return;

    InitialGroundPlane plane;
    {
        std::lock_guard<std::mutex> lock(terrain_mutex_);
        if (!initial_ground_plane_valid_ ||
            std::abs(initial_ground_plane_.normal.z) <= 1e-6F)
            return;
        plane = initial_ground_plane_;
    }

    std::vector<TerrainPoint> plane_points;
    const double spacing = std::max(0.10, resolution_);
    const double radius_squared =
        ground_init_fit_radius_ * ground_init_fit_radius_;
    for (double offset_y = -ground_init_fit_radius_;
         offset_y <= ground_init_fit_radius_ + 1e-9;
         offset_y += spacing) {

        for (double offset_x = -ground_init_fit_radius_;
             offset_x <= ground_init_fit_radius_ + 1e-9;
             offset_x += spacing) {

            if (offset_x * offset_x + offset_y * offset_y > radius_squared)
                continue;
            const double z = static_cast<double>(plane.anchor.z) -
                (static_cast<double>(plane.normal.x) * offset_x +
                 static_cast<double>(plane.normal.y) * offset_y) /
                    static_cast<double>(plane.normal.z);
            plane_points.push_back({
                static_cast<float>(plane.anchor.x + offset_x),
                static_cast<float>(plane.anchor.y + offset_y),
                static_cast<float>(z)});
        }
    }

    CloudMsg plane_cloud;
    plane_cloud.header = source_cloud.header;
    plane_cloud.header.frame_id = odom_frame_;
    sensor_msgs::PointCloud2Modifier modifier(plane_cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(plane_points.size());
    sensor_msgs::PointCloud2Iterator<float> iter_x(plane_cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(plane_cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(plane_cloud, "z");
    for (const auto &point : plane_points) {

        *iter_x = point.x;
        *iter_y = point.y;
        *iter_z = point.z;
        ++iter_x;
        ++iter_y;
        ++iter_z;
    }
    plane_cloud.is_dense = true;
    initial_ground_plane_publisher_->publish(plane_cloud);
}

/**
 * @brief 处理形态切换
 * @param msg 1 = h1（高形态），2 = h2（低形态）
 * @note 形态只改变代价判定的碰撞高度，不改变几何观测。切换后立即重发
 * 随形态变化的地图；发布方约定使用 reliable + transient_local。
 */
void TerrainMappingNode::onForm(
    const std_msgs::msg::UInt8::ConstSharedPtr msg
) {

    if (!msg)
        return;
    RobotForm form;
    if (msg->data == 1U) {
        
        form = RobotForm::kH1;
    } else if (msg->data == 2U) {
        
        form = RobotForm::kH2;
    } else {
        
        RCLCPP_WARN(
            get_logger(),
            "Ignoring /robot_form value %u; expected 1 (h1) or 2 (h2)",
            msg->data);
        return;
    }

    {
        std::lock_guard<std::mutex> lock(terrain_mutex_);
        if (robot_form_ == form)
            return;
        robot_form_ = form;
    }
    RCLCPP_INFO(
        get_logger(),
        "Robot form switch: %s (collision height %.2f m)",
        form == RobotForm::kH2 ? "h1 -> h2" : "h2 -> h1",
        formCollisionHeight(form));
    publishFormDependentMaps();
}

void TerrainMappingNode::publishFormDependentMaps() {

    std_msgs::msg::Header header;
    {
        std::lock_guard<std::mutex> lock(terrain_mutex_);
        if (!terrain_grid_initialized_ || !last_map_header_valid_)
            return;
        header = last_map_header_;
    }

    // 随形态变化的输出只有这三张图；permissive / covered / keepout /
    // features 都是 h2 视角派生，与形态无关，无需重发。
    if (publish_nav_cost_map_ && nav_cost_map_publisher_) {

        nav_msgs::msg::OccupancyGrid nav_cost_map;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            const bool ready = fillTerrainGridLocked(
                nav_cost_map,
                header,
                [this](const TerrainCell &cell) {
                    return computeNavCost(cell);
                });
            if (!ready)
                return;
        }
        nav_cost_map_publisher_->publish(nav_cost_map);
    }
    if (publish_traversability_map_ && traversability_map_publisher_) {

        nav_msgs::msg::OccupancyGrid traversability_map;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            const bool ready = fillTerrainGridLocked(
                traversability_map,
                header,
                [this](const TerrainCell &cell) {
                    return computeTraversabilityCost(cell, robot_form_);
                });
            if (!ready)
                return;
        }
        traversability_map_publisher_->publish(traversability_map);
    }
    if (publish_clearance_map_ && clearance_map_publisher_) {

        nav_msgs::msg::OccupancyGrid clearance_map;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            const bool ready = fillTerrainGridLocked(
                clearance_map,
                header,
                [this](const TerrainCell &cell) {
                    return computeClearanceMapValue(cell);
                });
            if (!ready)
                return;
        }
        clearance_map_publisher_->publish(clearance_map);
    }
}

void TerrainMappingNode::publishDebugOutputs(
    const CloudMsg &source_cloud,
    const std::vector<TerrainPoint> &filtered_points,
    bool publish_maps
) {

    if (publish_filtered_cloud_ && filtered_cloud_publisher_) {

        CloudMsg filtered_cloud;
        filtered_cloud.header = source_cloud.header;
        filtered_cloud.header.frame_id = odom_frame_;
        sensor_msgs::PointCloud2Modifier modifier(filtered_cloud);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(filtered_points.size());

        sensor_msgs::PointCloud2Iterator<float> iter_x(filtered_cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(filtered_cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(filtered_cloud, "z");
        for (const auto & point : filtered_points) {

            *iter_x = point.x;
            *iter_y = point.y;
            *iter_z = point.z;
            ++ iter_x;
            ++ iter_y;
            ++ iter_z;
        }
        filtered_cloud.is_dense = true;
        filtered_cloud_publisher_->publish(filtered_cloud);
    }

    if (!publish_maps)
        return;

    publishInitialGroundPlane(source_cloud);

    // 发布观测地图
    if (publish_observed_map_ && observed_map_publisher_) {

        nav_msgs::msg::OccupancyGrid observed_map;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            const bool ready = fillTerrainGridLocked(
                observed_map,
                source_cloud.header,
                [](const TerrainCell &cell) {
                    return static_cast<std::int8_t>(cell.observed ? 0 : -1);
                });
            if (!ready)
                return;
        }
        observed_map_publisher_->publish(observed_map);
    }

    // 发布地面候选地图
    if (publish_ground_candidate_map_ && ground_candidate_map_publisher_) {

        nav_msgs::msg::OccupancyGrid ground_candidate_map;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            const bool ready = fillTerrainGridLocked(
                ground_candidate_map,
                source_cloud.header,
                [](const TerrainCell &cell) {
                    if (cell.support_seed)
                        return static_cast<std::int8_t>(100);
                    return static_cast<std::int8_t>(
                        cell.support_valid ? 0 : -1);
                });
            if (!ready)
                return;
        }
        ground_candidate_map_publisher_->publish(ground_candidate_map);
    }

    // 发布地面点云
    if (publish_ground_cloud_ && ground_cloud_publisher_) {

        std::vector<TerrainPoint> ground_points;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            if (!terrain_grid_initialized_)
                return;

            ground_points.reserve(terrain_grid_.size());
            for (std::size_t index = 0U; index < terrain_grid_.size(); ++ index) {

                const auto &cell = terrain_grid_[index];
                if (!cell.ground_valid)
                    continue;

                const std::size_t grid_x = index % terrain_grid_width_cells_;
                const std::size_t grid_y = index / terrain_grid_width_cells_;
                ground_points.push_back({
                    static_cast<float>(terrain_origin_x_ +
                        (static_cast<double>(grid_x) + 0.5) * resolution_),
                    static_cast<float>(terrain_origin_y_ +
                        (static_cast<double>(grid_y) + 0.5) * resolution_),
                    cell.ground_z});
            }
        }

        CloudMsg ground_cloud;
        ground_cloud.header = source_cloud.header;
        ground_cloud.header.frame_id = odom_frame_;
        sensor_msgs::PointCloud2Modifier modifier(ground_cloud);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(ground_points.size());
        sensor_msgs::PointCloud2Iterator<float> iter_x(ground_cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(ground_cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(ground_cloud, "z");
        for (const auto &point : ground_points) {

            *iter_x = point.x;
            *iter_y = point.y;
            *iter_z = point.z;
            ++ iter_x;
            ++ iter_y;
            ++ iter_z;
        }
        ground_cloud.is_dense = true;
        ground_cloud_publisher_->publish(ground_cloud);
    }

    // 将显示上限内的真实坡度线性映射到 0~100。
    if (publish_slope_map_ && slope_map_publisher_) {

        nav_msgs::msg::OccupancyGrid slope_map;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            const bool ready = fillTerrainGridLocked(
                slope_map,
                source_cloud.header,
                [this](const TerrainCell &cell) {
                    if (!cell.ground_valid)
                        return static_cast<std::int8_t>(-1);
                    const double normalized_slope = std::clamp(
                        cell.slope_deg / slope_visualization_max_deg_,
                        0.0,
                        1.0);
                    return static_cast<std::int8_t>(
                        std::lround(normalized_slope * 100.0));
                });
            if (!ready)
                return;
        }
        slope_map_publisher_->publish(slope_map);
    }

    // 发布障碍物点云
    if (publish_obstacle_cloud_ && obstacle_cloud_publisher_) {

        std::vector<TerrainPoint> obstacle_points;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            if (!terrain_grid_initialized_)
                return;

            obstacle_points.reserve(terrain_grid_.size());
            for (std::size_t index = 0U; index < terrain_grid_.size(); ++ index) {

                const auto &cell = terrain_grid_[index];
                const std::uint32_t total_hits =
                    cell.obstacle_low_count + cell.obstacle_high_count;
                if (total_hits < min_obstacle_points_ ||
                    !std::isfinite(cell.obstacle_max_z))
                    continue;

                const std::size_t grid_x = index % terrain_grid_width_cells_;
                const std::size_t grid_y = index / terrain_grid_width_cells_;
                obstacle_points.push_back({
                    static_cast<float>(terrain_origin_x_ +
                        (static_cast<double>(grid_x) + 0.5) * resolution_),
                    static_cast<float>(terrain_origin_y_ +
                        (static_cast<double>(grid_y) + 0.5) * resolution_),
                    cell.obstacle_max_z});
            }
        }

        CloudMsg obstacle_cloud;
        obstacle_cloud.header = source_cloud.header;
        obstacle_cloud.header.frame_id = odom_frame_;
        sensor_msgs::PointCloud2Modifier modifier(obstacle_cloud);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(obstacle_points.size());
        sensor_msgs::PointCloud2Iterator<float> iter_x(obstacle_cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(obstacle_cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(obstacle_cloud, "z");
        for (const auto &point : obstacle_points) {

            *iter_x = point.x;
            *iter_y = point.y;
            *iter_z = point.z;
            ++ iter_x;
            ++ iter_y;
            ++ iter_z;
        }
        obstacle_cloud.is_dense = true;
        obstacle_cloud_publisher_->publish(obstacle_cloud);
    }

    // 发布障碍物地图
    if (publish_obstacle_map_ && obstacle_map_publisher_) {

        nav_msgs::msg::OccupancyGrid obstacle_map;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            const bool ready = fillTerrainGridLocked(
                obstacle_map,
                source_cloud.header,
                [this](const TerrainCell &cell) {
                    if (obstacleValidForForm(cell, robot_form_))
                        return static_cast<std::int8_t>(100);
                    return static_cast<std::int8_t>(
                        cell.ground_valid ? 0 : -1);
                });
            if (!ready)
                return;
        }
        obstacle_map_publisher_->publish(obstacle_map);
    }

    // 发布综合可通行性地图。
    if (publish_traversability_map_ && traversability_map_publisher_) {

        nav_msgs::msg::OccupancyGrid traversability_map;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            const bool ready = fillTerrainGridLocked(
                traversability_map,
                source_cloud.header,
                [this](const TerrainCell &cell) {
                    return computeTraversabilityCost(cell, robot_form_);
                });
            if (!ready)
                return;
        }
        traversability_map_publisher_->publish(traversability_map);
    }

    // 发布净空调试图；没有检测到稳定顶部层时保持 unknown。
    if (publish_clearance_map_ && clearance_map_publisher_) {

        nav_msgs::msg::OccupancyGrid clearance_map;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            const bool ready = fillTerrainGridLocked(
                clearance_map,
                source_cloud.header,
                [this](const TerrainCell &cell) {
                    return computeClearanceMapValue(cell);
                });
            if (!ready)
                return;
        }
        clearance_map_publisher_->publish(clearance_map);
    }

    // 发布覆盖结构候选图，不将候选结果直接接入 Nav2。
    if (publish_covered_map_ && covered_map_publisher_) {

        nav_msgs::msg::OccupancyGrid covered_map;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            const bool ready = fillTerrainGridLocked(
                covered_map,
                source_cloud.header,
                [this](const TerrainCell &cell) {
                    return computeCoveredMapValue(cell);
                });
            if (!ready)
                return;
        }
        covered_map_publisher_->publish(covered_map);
    }

    const bool publish_nav_outputs = publish_nav_cost_map_ ||
        publish_nav_cost_permissive_map_ ||
        publish_covered_keepout_ ||
        publish_terrain_features_ ||
        publish_feature_markers_;
    if (publish_nav_outputs) {

        nav_msgs::msg::OccupancyGrid nav_cost_map;
        nav_msgs::msg::OccupancyGrid nav_cost_permissive_map;
        nav_msgs::msg::OccupancyGrid covered_keepout;
        bool maps_ready = false;
        {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            if (terrain_grid_initialized_) {

                if (publish_terrain_features_ || publish_feature_markers_)
                    updateCoveredFeaturesLocked();
                if (publish_nav_cost_map_ && nav_cost_map_publisher_) {

                    initializeOccupancyGridLocked(
                        nav_cost_map,
                        source_cloud.header);
                    for (std::size_t index = 0U;
                         index < terrain_grid_.size();
                         ++index) {

                        nav_cost_map.data[index] =
                            computeNavCost(terrain_grid_[index]);
                    }
                }
                if (publish_nav_cost_permissive_map_ &&
                    nav_cost_permissive_map_publisher_) {

                    initializeOccupancyGridLocked(
                        nav_cost_permissive_map,
                        source_cloud.header);
                    for (std::size_t index = 0U;
                         index < terrain_grid_.size();
                         ++index) {

                        nav_cost_permissive_map.data[index] =
                            computeNavCostPermissive(terrain_grid_[index]);
                    }
                }
                if (publish_covered_keepout_ && covered_keepout_publisher_) {

                    initializeOccupancyGridLocked(
                        covered_keepout,
                        source_cloud.header);
                    fillCoveredKeepoutLocked(covered_keepout.data);
                }
                last_map_header_ = source_cloud.header;
                last_map_header_.frame_id = odom_frame_;
                last_map_header_valid_ = true;
                maps_ready = true;
            }
        }
        if (maps_ready) {

            if (publish_nav_cost_map_ && nav_cost_map_publisher_)
                nav_cost_map_publisher_->publish(nav_cost_map);
            if (publish_nav_cost_permissive_map_ &&
                nav_cost_permissive_map_publisher_)
                nav_cost_permissive_map_publisher_->publish(
                    nav_cost_permissive_map);
            if (publish_covered_keepout_ && covered_keepout_publisher_)
                covered_keepout_publisher_->publish(covered_keepout);
            publishTerrainFeatures(source_cloud);
            publishFeatureMarkers(source_cloud);
        }
    }
}

/**
 * @brief 尝试匹配待处理的点云
 */
void TerrainMappingNode::tryMatchPendingClouds() {

    std::vector<MatchedInput> matched_inputs;
    std::size_t expired_count = 0U;
    std::size_t overflow_dropped = 0U;
    // 锁定同步互斥量，确保线程安全
    {
        std::lock_guard<std::mutex> lock(sync_mutex_);
        if (pending_clouds_.empty()) return;

        if (!odom_buffer_.empty()) {

            const std::int64_t newest_odom_stamp_ns =
                odom_buffer_.back().stamp_ns;
            auto pending = pending_clouds_.begin();
            while (pending != pending_clouds_.end()) {

                // Odom 尚未追上该帧时继续等待，避免过早使用旧位姿。
                if (pending->stamp_ns > newest_odom_stamp_ns)
                    break;

                OdomSample matched_odom;
                if (findNearestOdomLocked(pending->stamp_ns, matched_odom)) {

                    matched_inputs.push_back(
                        MatchedInput{pending->msg, matched_odom});
                    pending = pending_clouds_.erase(pending);
                    continue;
                }

                const auto odom_ahead_ns = static_cast<std::uint64_t>(
                    newest_odom_stamp_ns - pending->stamp_ns);
                if (odom_ahead_ns >
                    static_cast<std::uint64_t>(max_sync_delay_ns_)) {

                    pending = pending_clouds_.erase(pending);
                    ++ expired_count;
                } else {

                    ++ pending;
                }
            }
        }

        while (pending_clouds_.size() > max_pending_cloud_size_) {

            pending_clouds_.pop_front();
            ++ overflow_dropped;
        }
    }

    if (expired_count > 0U) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Expired %zu cloud(s) without matching odometry within %ld ns",
            expired_count,
            static_cast<long>(max_sync_delay_ns_));
    }
    if (overflow_dropped > 0U) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Pending cloud queue overflow; dropped %zu oldest cloud(s)",
            overflow_dropped);
    }

    // 点云处理和发布可能较慢，不能占用同步缓存互斥锁。
    for (const auto &matched_input : matched_inputs)
        processMatchedCloud(matched_input);
}

/**
 * @brief 锁定同步缓存互斥量后，修剪里程计缓冲区
 */
void TerrainMappingNode::trimOdomBufferLocked() {

    // 该函数由持有 sync_mutex_ 的里程计回调调用。
    const std::size_t keep_before_insert = max_odom_buffer_size_ - 1U;
    while (odom_buffer_.size() > keep_before_insert)
        odom_buffer_.pop_front();
}

std::int64_t TerrainMappingNode::stampToNanoseconds(
    const rclcpp::Time &stamp
) const {

    return stamp.nanoseconds();
}

bool TerrainMappingNode::findNearestOdomLocked(
    std::int64_t cloud_stamp_ns,
    OdomSample &matched_odom
) const {

    if (cloud_stamp_ns < 0 || max_sync_delay_ns_ < 0)
        return false;

    // 调用者必须持有 sync_mutex_，保证搜索期间缓存不变化。
    if (odom_buffer_.empty()) return false;

    const auto absoluteDifference = [](
        std::int64_t lhs,
        std::int64_t rhs
    ) -> std::uint64_t {

        if (lhs >= rhs)
            return static_cast<std::uint64_t>(lhs - rhs);
        return static_cast<std::uint64_t>(rhs - lhs);
    };

    const auto lower = std::lower_bound(
        odom_buffer_.cbegin(),
        odom_buffer_.cend(),
        cloud_stamp_ns,
        [](const OdomSample & sample, std::int64_t stamp_ns) {
            return sample.stamp_ns < stamp_ns;
        }
    );

    const OdomSample *nearest = nullptr;

    if (lower == odom_buffer_.cbegin()) {

        nearest = &(*lower);
    } else if (lower == odom_buffer_.cend()) {

        nearest = &odom_buffer_.back();
    } else {

        const OdomSample & before = *(lower - 1);
        const OdomSample & after = *lower;

        const std::uint64_t before_difference = absoluteDifference(
            before.stamp_ns,
            cloud_stamp_ns
        );
        const std::uint64_t after_difference = absoluteDifference(
            after.stamp_ns,
            cloud_stamp_ns
        );

        // 时间相同的情况下固定选择较早的样本，保证结果确定。
        nearest = before_difference <= after_difference ? &before : &after;
    }

    const std::uint64_t difference = absoluteDifference(
        nearest->stamp_ns,
        cloud_stamp_ns
    );

    if (difference > static_cast<std::uint64_t>(max_sync_delay_ns_))
        return false;

    matched_odom = *nearest;
    return true;
}

}  // namespace small_point_lio_map_tools
