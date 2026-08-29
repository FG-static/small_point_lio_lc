#include <algorithm>
#include <cmath>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "small_point_lio_interfaces/msg/terrain_features.hpp"
#include "small_point_lio_interfaces/msg/terrain_transit_status.hpp"
#include "small_point_lio_map_tools/transit_state_machine.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace small_point_lio_map_tools {

// 过洞监视节点：把地形特征翻译成过洞流程的状态广播。
//
// 解耦边界：本节点只发布语义事件（/terrain/transit_status），不向下位机
// 发任何指令。形态切换由外部适配节点执行，完成后发布 /robot_form（1=h1,
// 2=h2, reliable + transient_local），本节点与地形节点共同消费。
// 过洞窗口内通过动态参数临时关闭地形节点的 covered_keepout_enable，
// 结束后恢复；地形节点缺省值必须为 true，保证失败时回到安全侧。
class PortalTransitNode final : public rclcpp::Node {
public:

    PortalTransitNode()
        : Node("portal_transit_node") {

        loadParams();

        auto features_cb =
            std::bind(&PortalTransitNode::onFeatures, this, std::placeholders::_1);
        features_sub_ = create_subscription<
            small_point_lio_interfaces::msg::TerrainFeatures>(
            features_topic_, 10, features_cb);
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            odom_topic_,
            rclcpp::SensorDataQoS(),
            std::bind(&PortalTransitNode::onOdom, this, std::placeholders::_1));
        // 发布方（适配节点）必须使用 reliable + transient_local。
        form_sub_ = create_subscription<std_msgs::msg::UInt8>(
            form_topic_,
            rclcpp::QoS(1).reliable().transient_local(),
            std::bind(&PortalTransitNode::onForm, this, std::placeholders::_1));

        status_publisher_ =
            create_publisher<small_point_lio_interfaces::msg::
                                 TerrainTransitStatus>(
                status_topic_,
                rclcpp::QoS(1).reliable().transient_local());

        // 定时驱动状态机：features 停发时也能触发超时/丢目标分支。
        const auto period = std::chrono::duration<double>(1.0 / timer_rate_hz_);
        timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period),
            std::bind(&PortalTransitNode::onTimer, this));

        RCLCPP_INFO(
            get_logger(),
            "Portal transit: features=%s odom=%s form=%s terrain_node=%s "
            "approach=%.2f wait_for_form=%s",
            features_topic_.c_str(),
            odom_topic_.c_str(),
            form_topic_.c_str(),
            terrain_node_name_.c_str(),
            params_.approach_radius,
            params_.wait_for_form ? "true" : "false");
    }

private:

    void loadParams() {

        features_topic_ = declare_parameter<std::string>(
            "features_topic", "/terrain/features");
        odom_topic_ = declare_parameter<std::string>("odom_topic", "/Odometry");
        form_topic_ = declare_parameter<std::string>("form_topic", "/robot_form");
        status_topic_ = declare_parameter<std::string>(
            "status_topic", "/terrain/transit_status");
        terrain_node_name_ = declare_parameter<std::string>(
            "terrain_node_name", "terrain_mapping_node");

        params_.approach_radius = declare_parameter<double>(
            "approach_radius", params_.approach_radius);
        params_.h1_height = declare_parameter<double>(
            "robot_height_h1", params_.h1_height);
        params_.h2_height = declare_parameter<double>(
            "robot_height_h2", params_.h2_height);
        params_.clearance_margin = declare_parameter<double>(
            "clearance_margin", params_.clearance_margin);
        params_.wait_for_form = declare_parameter<bool>(
            "wait_for_form", params_.wait_for_form);
        params_.wait_timeout_sec = declare_parameter<double>(
            "wait_timeout_sec", params_.wait_timeout_sec);
        params_.transit_timeout_sec = declare_parameter<double>(
            "transit_timeout_sec", params_.transit_timeout_sec);
        params_.retry_cooldown_sec = declare_parameter<double>(
            "retry_cooldown_sec", params_.retry_cooldown_sec);
        params_.passed_distance = declare_parameter<double>(
            "passed_distance", params_.passed_distance);
        const auto form_confirm_frames = declare_parameter<std::int64_t>(
            "form_confirm_frames",
            static_cast<std::int64_t>(params_.form_confirm_frames));
        const auto passed_confirm_frames = declare_parameter<std::int64_t>(
            "passed_confirm_frames",
            static_cast<std::int64_t>(params_.passed_confirm_frames));
        params_.form_confirm_frames =
            form_confirm_frames > 0 ? static_cast<std::size_t>(form_confirm_frames) : 1U;
        params_.passed_confirm_frames =
            passed_confirm_frames > 0
                ? static_cast<std::size_t>(passed_confirm_frames)
                : 1U;
        params_.features_max_age_sec = declare_parameter<double>(
            "features_max_age_sec", params_.features_max_age_sec);

        // 目标捕获的运动门控：只有机器人正朝洞口移动时才捕获新目标，
        // 避免路过洞口时误触发形态切换。是否「真的要过洞」的任务级判断
        // 以后由行为树给出。
        require_toward_motion_ = declare_parameter<bool>(
            "require_toward_motion", require_toward_motion_);
        toward_speed_min_ = declare_parameter<double>(
            "toward_speed_min", toward_speed_min_);
        toward_angle_deg_ = declare_parameter<double>(
            "toward_angle_deg", toward_angle_deg_);
        timer_rate_hz_ = declare_parameter<double>(
            "timer_rate_hz", timer_rate_hz_);
    }

    void onForm(const std_msgs::msg::UInt8::ConstSharedPtr msg) {

        if (!msg || (msg->data != 1U && msg->data != 2U)) {
            RCLCPP_WARN(
                get_logger(),
                "Ignoring /robot_form value; expected 1 (h1) or 2 (h2)");
            return;
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        robot_form_ = msg->data;
        last_form_time_ = nowSeconds();
    }

    void onOdom(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {

        if (!msg || !std::isfinite(msg->pose.pose.position.x) ||
            !std::isfinite(msg->pose.pose.position.y))
            return;
        std::lock_guard<std::mutex> lock(state_mutex_);
        have_pose_ = true;
        robot_x_ = msg->pose.pose.position.x;
        robot_y_ = msg->pose.pose.position.y;
        odom_time_ = stampToSeconds(msg->header.stamp);
    }

    // 接收到地形特征消息时更新区域信息
    void onFeatures(
        const small_point_lio_interfaces::msg::TerrainFeatures::ConstSharedPtr msg
    ) {

        if (!msg)
            return;
        std::vector<TransitRegionView> regions;
        regions.reserve(msg->regions.size());
        for (const auto &region : msg->regions) {

            TransitRegionView view;
            view.region_id = region.id;
            view.min_clearance = region.min_clearance;
            view.robot_inside = region.robot_inside;
            for (const auto portal_id : region.portal_ids) {
                
                for (const auto &portal : msg->portals) {
                    
                    // 遍历所有洞口，找到匹配的洞口
                    if (portal.id != portal_id)
                        continue;
                    view.portals.push_back(TransitPortalView{
                        portal.id,
                        portal.pose.pose.position.x,
                        portal.pose.pose.position.y});
                }
            }
            regions.push_back(std::move(view));
        }

        std::lock_guard<std::mutex> lock(state_mutex_);
        cached_regions_ = std::move(regions);
        cached_features_stamp_sec_ = stampToSeconds(msg->header.stamp);
        have_features_ = true;
        last_features_time_ = nowSeconds();
        stepMachine();
    }

    void onTimer() {

        std::lock_guard<std::mutex> lock(state_mutex_);
        // features 长时间停发时清空缓存，让状态机走丢目标分支。
        if (have_features_ &&
            nowSeconds() - last_features_time_ >
                std::max(1.0, params_.features_max_age_sec * 3.0)) {

            cached_regions_.clear();
        }
        stepMachine();
    }

    // 状态机步进，根据当前位置和地形特征更新状态
    void stepMachine() {

        const double now = nowSeconds();
        const auto result = machine_.update(
            robot_x_,
            robot_y_,
            robot_form_,
            acquireAllowed(),
            cached_features_stamp_sec_,
            now,
            cached_regions_);
        applyUpdate(result);
    }

    // 运动门控：朝目标洞口方向移动才允许捕获新目标，避免路过洞口时误
    // 触发形态切换。状态机只在 IDLE 捕获时消费该门控。
    bool acquireAllowed() {

        if (!require_toward_motion_)
            return true;
        if (!have_pose_)
            return false;

        const double dt = odom_time_ - last_motion_time_;
        if (last_motion_time_ < 0.0 || dt <= 1e-3)
            return false;
        const double dx = robot_x_ - last_motion_x_;
        const double dy = robot_y_ - last_motion_y_;
        last_motion_x_ = robot_x_;
        last_motion_y_ = robot_y_;
        last_motion_time_ = odom_time_;
        const double speed = std::hypot(dx, dy) / dt;
        if (speed < toward_speed_min_)
            return false;

        // 速度方向与最近 h2-only portal 方向的夹角门控。
        double best_distance = std::numeric_limits<double>::infinity();
        double portal_dx = 0.0;
        double portal_dy = 0.0;
        const double h1_min = params_.h1_height + params_.clearance_margin;
        const double h2_min = params_.h2_height + params_.clearance_margin;
        for (const auto &region : cached_regions_) {

            if (region.min_clearance < h2_min ||
                region.min_clearance >= h1_min)
                continue;
            for (const auto &portal : region.portals) {

                const double pdx = portal.x - robot_x_;
                const double pdy = portal.y - robot_y_;
                const double distance = std::hypot(pdx, pdy);
                if (distance < best_distance) {

                    best_distance = distance;
                    portal_dx = pdx;
                    portal_dy = pdy;
                }
            }
        }
        if (!std::isfinite(best_distance))
            return false;
        const double motion_norm = std::hypot(dx, dy);
        const double portal_norm = std::hypot(portal_dx, portal_dy);
        if (motion_norm < 1e-6 || portal_norm < 1e-6)
            return false;
        const double cos_angle =
            (dx * portal_dx + dy * portal_dy) / (motion_norm * portal_norm);
        const double angle_deg =
            std::acos(std::clamp(cos_angle, -1.0, 1.0)) * 180.0 / M_PI;
        return angle_deg <= toward_angle_deg_; // 角度小于等于允许角度，返回 true
    }

    // 根据更新结果应用状态变化
    void applyUpdate(const TransitUpdate &result) {

        if (result.keepout_open != last_keepout_request_) {

            last_keepout_request_ = result.keepout_open;
            setTerrainKeepout(!result.keepout_open);
        }
        if (!result.changed)
            return;

        small_point_lio_interfaces::msg::TerrainTransitStatus message;
        message.header.stamp = this->now();
        message.header.frame_id = "odom";
        message.state = static_cast<std::uint8_t>(result.state);
        message.portal_id = result.portal_id;
        message.region_id = result.region_id;
        message.min_clearance = result.min_clearance;
        status_publisher_->publish(message); // 发布状态消息

        static const char *kStateNames[] = {
            "IDLE",
            "APPROACHING",
            "WAITING_FORM_SWITCH",
            "FORM_READY",
            "TRANSITING",
            "PASSED",
            "BLOCKED_FATAL"};
        const auto state = static_cast<std::size_t>(result.state);
        RCLCPP_INFO(
            get_logger(),
            "Transit state: %s portal=%u region=%u min_clearance=%.2f",
            state < sizeof(kStateNames) / sizeof(kStateNames[0])
                ? kStateNames[state]
                : "?",
            result.portal_id,
            result.region_id,
            result.min_clearance);
    }

    void setTerrainKeepout(const bool enabled) {

        if (!param_client_)
            param_client_ =
                std::make_unique<rclcpp::AsyncParametersClient>(
                    this, terrain_node_name_);
        if (!param_client_->service_is_ready()) {

            RCLCPP_WARN(
                get_logger(),
                "Terrain node parameter service not ready; keepout "
                "request (%s) may not apply",
                enabled ? "enable" : "disable");
            return;
        }
        param_client_->set_parameters(
            {rclcpp::Parameter("covered_keepout_enable", enabled)});
        RCLCPP_INFO(
            get_logger(),
            "covered_keepout_enable -> %s",
            enabled ? "true" : "false");
    }

    double nowSeconds() const {

        return rclcpp::Time(this->now()).seconds();
    }

    static double stampToSeconds(const builtin_interfaces::msg::Time &stamp) {

        return rclcpp::Time(stamp).seconds();
    }

    // ==================== 参数 ====================
    std::string features_topic_;
    std::string odom_topic_;
    std::string form_topic_;
    std::string status_topic_;
    std::string terrain_node_name_;
    TransitParams params_;
    bool require_toward_motion_{true};
    double toward_speed_min_{0.10};
    double toward_angle_deg_{60.0};
    double timer_rate_hz_{5.0};

    // ==================== ROS 接口 ====================
    rclcpp::Subscription<small_point_lio_interfaces::msg::TerrainFeatures>::
        SharedPtr features_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr form_sub_;
    rclcpp::Publisher<small_point_lio_interfaces::msg::TerrainTransitStatus>::
        SharedPtr status_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::unique_ptr<rclcpp::AsyncParametersClient> param_client_;

    // ==================== 状态 ====================
    std::mutex state_mutex_;
    TransitStateMachine machine_;
    std::vector<TransitRegionView> cached_regions_;
    double cached_features_stamp_sec_{0.0};
    bool have_features_{false};
    double last_features_time_{-1.0};
    std::uint8_t robot_form_{1U};
    double last_form_time_{-1.0};
    bool have_pose_{false};
    double robot_x_{0.0};
    double robot_y_{0.0};
    double odom_time_{0.0};
    double last_motion_x_{0.0};
    double last_motion_y_{0.0};
    double last_motion_time_{-1.0};
    bool last_keepout_request_{false};
};

}  // namespace small_point_lio_map_tools

int main(int argc, char **argv) {

    rclcpp::init(argc, argv);
    rclcpp::spin(
        std::make_shared<small_point_lio_map_tools::PortalTransitNode>());
    rclcpp::shutdown();
    return 0;
}
