#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "small_point_lio_interfaces/msg/terrain_transit_status.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace small_point_lio_map_tools {

// 调试用假适配节点：模拟项目外「下位机切形态」的适配环节，让过洞流程在
// bag 回放里跑成闭环。真机上不要运行本节点——形态切换请走真实适配节点。
//
// 行为：收到 WAITING_FORM_SWITCH 后延迟 form_switch_delay_sec 发布
// /robot_form=2；收到 PASSED 后延迟 form_restore_delay_sec 发布
// /robot_form=1；期间流程状态发生变化（等待被放弃、别人先切了形态等）
// 就撤销未决动作。延迟计时基于消息戳与 /clock 比较，回放暂停时计时暂停。
class FakeFormAdapterNode final : public rclcpp::Node {
public:

    FakeFormAdapterNode()
        : Node("fake_form_adapter_node") {

        transit_topic_ = declare_parameter<std::string>(
            "transit_topic", "/terrain/transit_status");
        form_topic_ = declare_parameter<std::string>(
            "form_topic", "/robot_form");
        switch_delay_sec_ = declare_parameter<double>(
            "form_switch_delay_sec", switch_delay_sec_);
        restore_delay_sec_ = declare_parameter<double>(
            "form_restore_delay_sec", restore_delay_sec_);

        transit_sub_ = create_subscription<
            small_point_lio_interfaces::msg::TerrainTransitStatus>(
            transit_topic_,
            rclcpp::QoS(1).reliable().transient_local(),
            std::bind(
                &FakeFormAdapterNode::onTransit, this, std::placeholders::_1));
        form_pub_ = create_publisher<std_msgs::msg::UInt8>(
            form_topic_,
            rclcpp::QoS(1).reliable().transient_local());

        // 墙钟节拍 + sim 时间比较：回放暂停时 now() 不前进，延迟自然暂停。
        tick_timer_ = create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&FakeFormAdapterNode::onTick, this));

        RCLCPP_WARN(
            get_logger(),
            "FAKE form adapter running (switch=%.1fs restore=%.1fs); "
            "do NOT run this on the real robot",
            switch_delay_sec_,
            restore_delay_sec_);
    }

private:

    enum class Pending { kNone, kSwitchH2, kRestoreH1 };

    void onTransit(
        const small_point_lio_interfaces::msg::TerrainTransitStatus::ConstSharedPtr
            msg
    ) {

        if (!msg)
            return;
        using TerrainTransitStatus =
            small_point_lio_interfaces::msg::TerrainTransitStatus;
        const double stamp_sec =
            rclcpp::Time(msg->header.stamp).seconds();

        // 流程状态变了就撤销未决动作：等待超时放弃、或有人抢先切了形态。
        if (pending_ == Pending::kSwitchH2 &&
            msg->state != TerrainTransitStatus::STATE_WAITING_FORM_SWITCH) {
                
            RCLCPP_INFO(
                get_logger(), "Cancelled pending h2 switch (state now %u)",
                msg->state);
            pending_ = Pending::kNone;
        }
        if (pending_ == Pending::kRestoreH1 &&
            msg->state != TerrainTransitStatus::STATE_PASSED) {
                
            pending_ = Pending::kNone;
        }

        if (msg->state == TerrainTransitStatus::STATE_WAITING_FORM_SWITCH &&
            pending_ == Pending::kNone) {
                
            pending_ = Pending::kSwitchH2;
            deadline_sec_ = stamp_sec + switch_delay_sec_;
            RCLCPP_INFO(
                get_logger(),
                "WAITING_FORM_SWITCH (portal %u): publishing h2 in %.1fs",
                msg->portal_id,
                switch_delay_sec_);
        } else if (msg->state == TerrainTransitStatus::STATE_PASSED &&
                   pending_ == Pending::kNone) {
                       
            pending_ = Pending::kRestoreH1;
            deadline_sec_ = stamp_sec + restore_delay_sec_;
            RCLCPP_INFO(
                get_logger(),
                "PASSED: restoring h1 in %.1fs",
                restore_delay_sec_);
        }
    }

    void onTick() {

        if (pending_ == Pending::kNone ||
            now().seconds() < deadline_sec_)
            return;
        const bool to_h2 = pending_ == Pending::kSwitchH2;
        pending_ = Pending::kNone;

        std_msgs::msg::UInt8 form;
        form.data = to_h2 ? 2U : 1U;
        form_pub_->publish(form);
        RCLCPP_INFO(
            get_logger(),
            "FAKE adapter: /robot_form -> %s",
            to_h2 ? "h2" : "h1");
    }

    std::string transit_topic_;
    std::string form_topic_;
    double switch_delay_sec_{2.0};
    double restore_delay_sec_{1.0};

    rclcpp::Subscription<
        small_point_lio_interfaces::msg::TerrainTransitStatus>::SharedPtr
        transit_sub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr form_pub_;
    rclcpp::TimerBase::SharedPtr tick_timer_;

    Pending pending_{Pending::kNone};
    double deadline_sec_{0.0};
};

}  // namespace small_point_lio_map_tools

int main(int argc, char **argv) {

    rclcpp::init(argc, argv);
    rclcpp::spin(
        std::make_shared<small_point_lio_map_tools::FakeFormAdapterNode>());
    rclcpp::shutdown();
    return 0;
}
