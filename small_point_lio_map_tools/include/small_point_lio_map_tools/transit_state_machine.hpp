#ifndef SMALL_POINT_LIO_MAP_TOOLS__TRANSIT_STATE_MACHINE_HPP_
#define SMALL_POINT_LIO_MAP_TOOLS__TRANSIT_STATE_MACHINE_HPP_

#include <cstddef>
#include <cstdint>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <vector>

namespace small_point_lio_map_tools {

// 过洞状态机的纯逻辑部分，不依赖 ROS，便于单测驱动。
//
// 职责边界：本状态机只消费语义输入（features 摘要、当前形态、时间），
// 输出状态变化与 keepout 开关请求。它不发布下位机指令——形态切换的执行
// 方是外部适配节点，切完后把结果发回 /robot_form，这里只消费。
//
// 目标捕获只按「最近 + h2-only + 冷却外」启发式；「目标是否真的在洞后方」
// 属于任务层知识，接行为树时由其裁决。

enum class TransitState : std::uint8_t {
    kIdle = 0U,
    kApproaching = 1U,
    kWaitingFormSwitch = 2U,
    kFormReady = 3U,
    kTransiting = 4U,
    kPassed = 5U,
    kBlockedFatal = 6U,
};

// 由节点层从 /terrain/features + /Odometry 构建的单帧区域摘要。
struct TransitPortalView {
    std::uint32_t id{0U};
    double x{0.0};
    double y{0.0};
};

struct TransitRegionView {
    std::uint32_t region_id{0U};
    float min_clearance{0.0F};
    bool robot_inside{false};
    std::vector<TransitPortalView> portals;
};

struct TransitParams {
    double approach_radius{2.50};        // 视为「接近洞口」的距离
    double h1_height{1.50};              // h1 形态整车碰撞高度
    double h2_height{0.80};              // h2 形态整车碰撞高度
    double clearance_margin{0.10};
    bool wait_for_form{true};            // false = 广播一次等待就放弃
    double wait_timeout_sec{15.0};       // 等待形态切换的超时
    double transit_timeout_sec{30.0};    // 进入过洞流程后仍未进洞的超时
    double retry_cooldown_sec{10.0};     // 放弃/通过后对该区域的冷却
    double passed_distance{1.00};        // 离入口 portal 超过该距离才算出来
    std::size_t form_confirm_frames{2U}; // 形态与净空复核确认帧数
    std::size_t passed_confirm_frames{3U};
    double features_max_age_sec{1.00};   // 目标区域特征消失多久后放弃
};

struct TransitUpdate {
    bool changed{false};
    TransitState state{TransitState::kIdle};
    std::uint32_t portal_id{0U};
    std::uint32_t region_id{0U};
    float min_clearance{0.0F};
    // true 表示请求关闭 keepout（过洞窗口）。仅在值变化时由节点层落地。
    bool keepout_open{false};
};

class TransitStateMachine {
public:

    void reset();

    // form：1 = h1，2 = h2。allow_acquire 是运动/任务门控（例如机器人
    // 正朝洞口方向移动才允许捕获新目标），只影响 IDLE 捕获，不影响在途
    // 状态的目标跟踪。features_stamp_sec 为本帧特征时间，now_sec 为当前
    // 时间（同一时钟，秒）。
    TransitUpdate update(
        double robot_x,
        double robot_y,
        std::uint8_t form,
        bool allow_acquire,
        double features_stamp_sec,
        double now_sec,
        const std::vector<TransitRegionView> &regions);

    TransitState state() const { return state_; }
    std::uint32_t targetRegionId() const { return target_region_id_; }
    std::uint32_t targetPortalId() const { return target_portal_id_; }
    bool keepoutOpen() const { return keepout_open_; }
    // 测试与节点初始化用。
    TransitParams &params() { return params_; }

private:

    struct TargetedRegion {
        const TransitRegionView *region{nullptr};
    };

    const TransitRegionView *findRegion(
        const std::vector<TransitRegionView> &regions,
        std::uint32_t region_id) const;
    const TransitPortalView *findPortal(
        const TransitRegionView &region,
        std::uint32_t portal_id) const;
    // 结束当前过洞流程：恢复 keepout、对该区域冷却、回到 IDLE。
    TransitUpdate exitToIdle(
        double now_sec,
        TransitState final_state);
    bool onCooldown(std::uint32_t region_id, double now_sec) const;

    TransitParams params_;
    TransitState state_{TransitState::kIdle};
    std::uint32_t target_region_id_{0U};
    std::uint32_t target_portal_id_{0U};
    double target_portal_x_{0.0};
    double target_portal_y_{0.0};
    float target_min_clearance_{0.0F};
    double state_enter_sec_{0.0};
    double target_seen_sec_{0.0};
    double transit_enter_sec_{0.0};
    std::size_t form_confirm_count_{0U};
    std::size_t passed_confirm_count_{0U};
    bool was_inside_{false};
    bool keepout_open_{false};
    std::unordered_map<std::uint32_t, double> region_cooldown_until_;
};

inline void TransitStateMachine::reset() {

    state_ = TransitState::kIdle;
    target_region_id_ = 0U;
    target_portal_id_ = 0U;
    target_portal_x_ = 0.0;
    target_portal_y_ = 0.0;
    target_min_clearance_ = 0.0F;
    state_enter_sec_ = 0.0;
    target_seen_sec_ = 0.0;
    transit_enter_sec_ = 0.0;
    form_confirm_count_ = 0U;
    passed_confirm_count_ = 0U;
    was_inside_ = false;
    keepout_open_ = false;
    region_cooldown_until_.clear();
}

inline const TransitRegionView *TransitStateMachine::findRegion(
    const std::vector<TransitRegionView> &regions,
    const std::uint32_t region_id
) const {

    for (const auto &region : regions) {
        if (region.region_id == region_id)
            return &region;
    }
    return nullptr;
}

inline const TransitPortalView *TransitStateMachine::findPortal(
    const TransitRegionView &region,
    const std::uint32_t portal_id
) const {

    for (const auto &portal : region.portals) {
        if (portal.id == portal_id)
            return &portal;
    }
    return nullptr;
}

// 检查该区域是否在冷却中，冷却表示避免刚穿过/放弃的洞口又立即成为目标
inline bool TransitStateMachine::onCooldown(
    const std::uint32_t region_id,
    const double now_sec
) const {

    const auto it = region_cooldown_until_.find(region_id);
    return it != region_cooldown_until_.end() && now_sec < it->second;
}

inline TransitUpdate TransitStateMachine::exitToIdle(
    const double now_sec,
    const TransitState final_state
) {

    TransitUpdate result;
    result.changed = true;
    result.state = final_state;
    result.portal_id = target_portal_id_;
    result.region_id = target_region_id_;
    result.min_clearance = target_min_clearance_;
    result.keepout_open = false;
    if (target_region_id_ != 0U)
        region_cooldown_until_[target_region_id_] =
            now_sec + params_.retry_cooldown_sec;
    state_ = TransitState::kIdle;
    keepout_open_ = false;
    form_confirm_count_ = 0U;
    passed_confirm_count_ = 0U;
    was_inside_ = false;
    return result;
}

inline TransitUpdate TransitStateMachine::update(
    const double robot_x,
    const double robot_y,
    const std::uint8_t form,
    const bool allow_acquire,
    const double features_stamp_sec,
    const double now_sec,
    const std::vector<TransitRegionView> &regions
) {

    TransitUpdate result;
    result.state = state_;
    result.portal_id = target_portal_id_;
    result.region_id = target_region_id_;
    result.min_clearance = target_min_clearance_;
    result.keepout_open = keepout_open_;

    const double h2_min = params_.h2_height + params_.clearance_margin;
    const double h1_min = params_.h1_height + params_.clearance_margin;

    // ==================== 在途状态的目标跟踪 ====================
    if (state_ != TransitState::kIdle) {

        const auto *region = findRegion(regions, target_region_id_);
        if (region != nullptr) {

            target_seen_sec_ = features_stamp_sec;
            target_min_clearance_ = region->min_clearance;
            if (const auto *portal =
                    findPortal(*region, target_portal_id_)) {

                target_portal_x_ = portal->x;
                target_portal_y_ = portal->y;
            }
        } else if (features_stamp_sec - target_seen_sec_ >
                   params_.features_max_age_sec) {

            // 目标区域特征消失（滚出窗口或跟踪丢失），安全退出。
            return exitToIdle(now_sec, TransitState::kIdle);
        }

        // 近距复核被推翻：连最宽松形态都放不进去，广播致命并要求重规划。
        if (state_ == TransitState::kWaitingFormSwitch ||
            state_ == TransitState::kFormReady ||
            state_ == TransitState::kTransiting) {

            if (target_min_clearance_ < h2_min)
                return exitToIdle(now_sec, TransitState::kBlockedFatal);
        }
    }

    // ==================== 逐状态推进 ====================
    switch (state_) {

        case TransitState::kIdle: {

            if (!allow_acquire)
                break;

            // 只捕获 h2-only 区域（h1 过不去、h2 能过）：这是唯一必须
            // 走形态切换流程的目标；两形态都能过或都过不去的不归它管。
            const TransitRegionView *best = nullptr;
            double best_distance = params_.approach_radius;
            const TransitPortalView *best_portal = nullptr;
            for (const auto &region : regions) {

                if (region.min_clearance < h2_min ||
                    region.min_clearance >= h1_min)
                    continue;
                if (onCooldown(region.region_id, now_sec))
                    continue;
                // 遍历该区域的所有洞口，找到最近的一个
                for (const auto &portal : region.portals) {

                    const double dx = portal.x - robot_x;
                    const double dy = portal.y - robot_y;
                    const double distance = std::hypot(dx, dy);
                    if (distance >= best_distance)
                        continue;
                    best_distance = distance;
                    best = &region;
                    best_portal = &portal;
                }
            }
            if (best == nullptr || best_portal == nullptr)
                break;

            target_region_id_ = best->region_id;
            target_portal_id_ = best_portal->id;
            target_portal_x_ = best_portal->x;
            target_portal_y_ = best_portal->y;
            target_min_clearance_ = best->min_clearance;
            target_seen_sec_ = features_stamp_sec;
            keepout_open_ = false;
            form_confirm_count_ = 0U;
            passed_confirm_count_ = 0U;
            was_inside_ = false;
            result.changed = true;
            result.portal_id = target_portal_id_;
            result.region_id = target_region_id_;
            result.min_clearance = target_min_clearance_;
            result.keepout_open = false;
            // 先进入 APPROACHING 广播一次（行为树可在此阶段插入观察点），
            // 下一帧再按形态分流。
            state_ = TransitState::kApproaching;
            state_enter_sec_ = now_sec;
            result.state = state_;
            break;
        }

        case TransitState::kApproaching: {

            // 目标必然 h2-only；这里只按形态分流。
            if (form == 2U) {

                state_ = TransitState::kFormReady;
            } else {

                state_ = TransitState::kWaitingFormSwitch;
            }
            state_enter_sec_ = now_sec;
            result.changed = true;
            result.state = state_;
            break;
        }

        case TransitState::kWaitingFormSwitch: {

            if (form == 2U) {

                state_ = TransitState::kFormReady;
                state_enter_sec_ = now_sec;
                form_confirm_count_ = 0U;
                result.changed = true;
                result.state = state_;
            } else if (!params_.wait_for_form ||
                       now_sec - state_enter_sec_ >
                           params_.wait_timeout_sec) {

                // 等待被拒绝或超时：放弃该区域并冷却，等待任务层介入。
                result = exitToIdle(now_sec, TransitState::kIdle);
            }
            break;
        }

        case TransitState::kFormReady: {

            // 形态与净空复核连续确认后才开 keepout 进洞；形态被切回则退回等待。
            if (form != 2U) {

                state_ = TransitState::kWaitingFormSwitch;
                state_enter_sec_ = now_sec;
                form_confirm_count_ = 0U;
                result.changed = true;
                result.state = state_;
                break;
            }
            ++form_confirm_count_;
            if (form_confirm_count_ >= params_.form_confirm_frames) {

                state_ = TransitState::kTransiting;
                state_enter_sec_ = now_sec;
                transit_enter_sec_ = now_sec;
                keepout_open_ = true;
                was_inside_ = false;
                passed_confirm_count_ = 0U;
                result.changed = true;
                result.state = state_;
                result.keepout_open = true;
            }
            break;
        }

        case TransitState::kTransiting: {

            const auto *region = findRegion(regions, target_region_id_);
            const bool inside = region != nullptr && region->robot_inside;
            if (inside) {

                was_inside_ = true;
                passed_confirm_count_ = 0U;
            }
            if (was_inside_) {

                // 出洞判定防抖：离开区域且远离入口 portal 持续 N 帧。
                const double dx = target_portal_x_ - robot_x;
                const double dy = target_portal_y_ - robot_y;
                const bool away =
                    std::hypot(dx, dy) > params_.passed_distance;
                if (!inside && away) {

                    ++passed_confirm_count_;
                } else {

                    passed_confirm_count_ = 0U;
                }
                if (passed_confirm_count_ >= params_.passed_confirm_frames) {

                    result = exitToIdle(now_sec, TransitState::kPassed);
                }
            } else if (now_sec - transit_enter_sec_ >
                       params_.transit_timeout_sec) {

                // 一直没能进洞（keepout 未放开/规划失败等），放弃并冷却。
                result = exitToIdle(now_sec, TransitState::kIdle);
            }
            break;
        }

        case TransitState::kPassed:
        case TransitState::kBlockedFatal:
            // 一次性状态不会驻留（exitToIdle 已回 IDLE），防御性兜底。
            state_ = TransitState::kIdle;
            break;
    }

    return result;
}

}  // namespace small_point_lio_map_tools

#endif  // SMALL_POINT_LIO_MAP_TOOLS__TRANSIT_STATE_MACHINE_HPP_
