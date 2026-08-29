#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "small_point_lio_map_tools/transit_state_machine.hpp"

namespace small_point_lio_map_tools {
namespace {

constexpr double kRobotX = 0.0;
constexpr double kRobotY = 0.0;
constexpr double kPortalX = 1.50;
constexpr double kPortalY = 0.0;

// h2-only 区域：净空 1.2 m 落在 [h2+margin, h1+margin)。
TransitRegionView makeH2OnlyRegion(
    const std::uint32_t region_id = 7U,
    const float min_clearance = 1.20F
) {

    TransitRegionView region;
    region.region_id = region_id;
    region.min_clearance = min_clearance;
    region.robot_inside = false;
    region.portals.push_back(TransitPortalView{11U, kPortalX, kPortalY});
    return region;
}

TransitParams makeParams() {

    TransitParams params;
    params.approach_radius = 2.50;
    params.h1_height = 1.50;
    params.h2_height = 0.80;
    params.clearance_margin = 0.10;
    params.wait_for_form = true;
    params.wait_timeout_sec = 15.0;
    params.transit_timeout_sec = 30.0;
    params.retry_cooldown_sec = 10.0;
    params.passed_distance = 1.00;
    params.form_confirm_frames = 2U;
    params.passed_confirm_frames = 3U;
    params.features_max_age_sec = 1.00;
    return params;
}

}  // namespace

TEST(TransitStateMachineTest, AcquiresH2OnlyPortalAndWaitsForFormSwitch) {

    TransitStateMachine machine;
    machine.reset();
    machine.params() = makeParams();
    const auto regions = std::vector<TransitRegionView>{makeH2OnlyRegion()};

    const auto first = machine.update(
        kRobotX, kRobotY, 1U, true, 10.0, 10.0, regions);
    EXPECT_TRUE(first.changed);
    EXPECT_EQ(first.state, TransitState::kApproaching);
    EXPECT_EQ(first.region_id, 7U);
    EXPECT_EQ(first.portal_id, 11U);

    const auto second = machine.update(
        kRobotX, kRobotY, 1U, true, 10.1, 10.1, regions);
    EXPECT_TRUE(second.changed);
    EXPECT_EQ(second.state, TransitState::kWaitingFormSwitch);
    EXPECT_FALSE(second.keepout_open);
}

TEST(TransitStateMachineTest, FullPassSequenceWithFormSwitch) {

    TransitStateMachine machine;
    machine.reset();
    machine.params() = makeParams();
    auto regions = std::vector<TransitRegionView>{makeH2OnlyRegion()};

    machine.update(kRobotX, kRobotY, 1U, true, 10.0, 10.0, regions);
    machine.update(kRobotX, kRobotY, 1U, true, 10.1, 10.1, regions);

    // 形态切换确认：FORM_READY 需要连续 form_confirm_frames(=2) 帧。
    const auto ready = machine.update(
        kRobotX, kRobotY, 2U, true, 10.2, 10.2, regions);
    EXPECT_TRUE(ready.changed);
    EXPECT_EQ(ready.state, TransitState::kFormReady);

    EXPECT_FALSE(machine.update(
        kRobotX, kRobotY, 2U, true, 10.3, 10.3, regions).changed);

    const auto transiting = machine.update(
        kRobotX, kRobotY, 2U, true, 10.4, 10.4, regions);
    EXPECT_TRUE(transiting.changed);
    EXPECT_EQ(transiting.state, TransitState::kTransiting);
    EXPECT_TRUE(transiting.keepout_open);

    // 进洞：robot_inside 置位。
    regions[0].robot_inside = true;
    const auto inside = machine.update(
        1.6, kRobotY, 2U, true, 10.5, 10.5, regions);
    EXPECT_FALSE(inside.changed);

    // 出洞：离开区域且远离入口 portal，连续 passed_confirm_frames 帧。
    regions[0].robot_inside = false;
    TransitUpdate last;
    for (std::size_t frame = 0U; frame < 3U; ++frame) {

        last = machine.update(
            5.0, kRobotY, 2U, true, 10.6 + 0.1 * static_cast<double>(frame),
            10.6 + 0.1 * static_cast<double>(frame), regions);
    }
    EXPECT_TRUE(last.changed);
    EXPECT_EQ(last.state, TransitState::kPassed);
    EXPECT_FALSE(last.keepout_open);

    // PASSED 是一次性广播，状态机内部已回到 IDLE，且区域进入冷却。
    const auto after = machine.update(
        5.0, kRobotY, 2U, true, 11.0, 11.0, regions);
    EXPECT_FALSE(after.changed);
    EXPECT_EQ(machine.state(), TransitState::kIdle);
}

TEST(TransitStateMachineTest, BlockedFatalWhenClearanceDropsBelowH2) {

    TransitStateMachine machine;
    machine.reset();
    machine.params() = makeParams();
    auto regions = std::vector<TransitRegionView>{makeH2OnlyRegion()};

    machine.update(kRobotX, kRobotY, 1U, true, 10.0, 10.0, regions);
    machine.update(kRobotX, kRobotY, 1U, true, 10.1, 10.1, regions);

    // 近距复核后净空跌破 h2+margin：广播致命，恢复 keepout。
    regions[0].min_clearance = 0.50F;
    const auto fatal = machine.update(
        kRobotX, kRobotY, 1U, true, 10.2, 10.2, regions);
    EXPECT_TRUE(fatal.changed);
    EXPECT_EQ(fatal.state, TransitState::kBlockedFatal);
    EXPECT_FALSE(fatal.keepout_open);

    // 冷却期内不重复捕获同一区域。
    const auto after = machine.update(
        kRobotX, kRobotY, 1U, true, 10.3, 10.3, regions);
    EXPECT_FALSE(after.changed);
    EXPECT_EQ(machine.state(), TransitState::kIdle);
}

TEST(TransitStateMachineTest, WaitTimeoutAbortsAndCooldowns) {

    TransitStateMachine machine;
    machine.reset();
    machine.params() = makeParams();
    const auto regions = std::vector<TransitRegionView>{makeH2OnlyRegion()};

    machine.update(kRobotX, kRobotY, 1U, true, 10.0, 10.0, regions);
    machine.update(kRobotX, kRobotY, 1U, true, 10.1, 10.1, regions);

    const auto timeout = machine.update(
        kRobotX, kRobotY, 1U, true, 10.2, 10.1 + 15.5, regions);
    EXPECT_TRUE(timeout.changed);
    EXPECT_EQ(timeout.state, TransitState::kIdle);
    EXPECT_FALSE(timeout.keepout_open);

    const auto reacquire = machine.update(
        kRobotX, kRobotY, 1U, true, 25.6, 25.6, regions);
    EXPECT_FALSE(reacquire.changed);
}

TEST(TransitStateMachineTest, AbortPolicyBroadcastsOnceThenGivesUp) {

    TransitStateMachine machine;
    machine.reset();
    machine.params() = makeParams();
    machine.params().wait_for_form = false;
    const auto regions = std::vector<TransitRegionView>{makeH2OnlyRegion()};

    machine.update(kRobotX, kRobotY, 1U, true, 10.0, 10.0, regions);
    const auto waiting = machine.update(
        kRobotX, kRobotY, 1U, true, 10.1, 10.1, regions);
    EXPECT_EQ(waiting.state, TransitState::kWaitingFormSwitch);

    const auto give_up = machine.update(
        kRobotX, kRobotY, 1U, true, 10.2, 10.2, regions);
    EXPECT_TRUE(give_up.changed);
    EXPECT_EQ(give_up.state, TransitState::kIdle);
    EXPECT_FALSE(give_up.keepout_open);
}

TEST(TransitStateMachineTest, IgnoresPortalsPassableInH1OrBelowH2) {

    TransitStateMachine machine;
    machine.reset();
    machine.params() = makeParams();

    // 高净空区域（h1 可过）不是过洞流程的目标。
    TransitRegionView tall = makeH2OnlyRegion(1U, 2.00F);
    // 低于 h2 的区域不产生 portal，正常不会出现；防御性跳过。
    TransitRegionView low = makeH2OnlyRegion(2U, 0.50F);
    const auto regions = std::vector<TransitRegionView>{tall, low};

    const auto result = machine.update(
        kRobotX, kRobotY, 1U, true, 10.0, 10.0, regions);
    EXPECT_FALSE(result.changed);
    EXPECT_EQ(machine.state(), TransitState::kIdle);
}

TEST(TransitStateMachineTest, GateBlocksAcquisitionButNotTracking) {

    TransitStateMachine machine;
    machine.reset();
    machine.params() = makeParams();
    const auto regions = std::vector<TransitRegionView>{makeH2OnlyRegion()};

    // 门控关闭时不得捕获。
    const auto gated = machine.update(
        kRobotX, kRobotY, 1U, false, 10.0, 10.0, regions);
    EXPECT_FALSE(gated.changed);

    // 门控放开后正常捕获。
    const auto acquired = machine.update(
        kRobotX, kRobotY, 1U, true, 10.1, 10.1, regions);
    EXPECT_TRUE(acquired.changed);
    EXPECT_EQ(acquired.state, TransitState::kApproaching);
}

TEST(TransitStateMachineTest, TargetLossExitsAndCooldowns) {

    TransitStateMachine machine;
    machine.reset();
    machine.params() = makeParams();
    const auto regions = std::vector<TransitRegionView>{makeH2OnlyRegion()};

    machine.update(kRobotX, kRobotY, 1U, true, 10.0, 10.0, regions);
    machine.update(kRobotX, kRobotY, 1U, true, 10.1, 10.1, regions);

    // 特征消失超过 features_max_age：安全退出并冷却。
    const auto lost = machine.update(
        kRobotX, kRobotY, 1U, true, 12.0, 12.0,
        std::vector<TransitRegionView>{});
    EXPECT_TRUE(lost.changed);
    EXPECT_EQ(lost.state, TransitState::kIdle);
    EXPECT_FALSE(lost.keepout_open);
}

TEST(TransitStateMachineTest, TransitTimeoutWhenNeverInside) {

    TransitStateMachine machine;
    machine.reset();
    machine.params() = makeParams();
    auto regions = std::vector<TransitRegionView>{makeH2OnlyRegion()};

    machine.update(kRobotX, kRobotY, 1U, true, 10.0, 10.0, regions);
    machine.update(kRobotX, kRobotY, 1U, true, 10.1, 10.1, regions);
    machine.update(kRobotX, kRobotY, 2U, true, 10.2, 10.2, regions);
    machine.update(kRobotX, kRobotY, 2U, true, 10.3, 10.3, regions);
    machine.update(kRobotX, kRobotY, 2U, true, 10.4, 10.4, regions);
    ASSERT_EQ(machine.state(), TransitState::kTransiting);

    // 一直没进洞：超过 transit_timeout 后放弃。
    const auto timeout = machine.update(
        kRobotX, kRobotY, 2U, true, 10.5, 10.4 + 30.5, regions);
    EXPECT_TRUE(timeout.changed);
    EXPECT_EQ(timeout.state, TransitState::kIdle);
    EXPECT_FALSE(timeout.keepout_open);
}

}  // namespace small_point_lio_map_tools
