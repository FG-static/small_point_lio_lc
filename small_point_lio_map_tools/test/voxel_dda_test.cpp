#include "small_point_lio_map_tools/voxel_dda.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

namespace small_point_lio_map_tools {
namespace {

using Point = VoxelDDA::Point;
using Index = std::array<int, 3>;

// 逐格核对顺序和两个交点，同时验证前一格的出口恰好是后一格的入口。
void expectPath(const Point & origin, const Point & end, double resolution,
                const std::vector<VoxelInterval> & expected) {
    VoxelDDA ray(origin, end, resolution);
    double previous_exit = 0.0;
    for (const auto & segment : expected) {
        SCOPED_TRACE(::testing::PrintToString(segment.index));
        const auto actual = ray.next();
        ASSERT_TRUE(actual.has_value());
        ASSERT_EQ(actual->index, segment.index);
        EXPECT_EQ(actual->t_enter_m, previous_exit);
        EXPECT_GT(actual->t_exit_m, actual->t_enter_m);
        EXPECT_NEAR(actual->t_enter_m, segment.t_enter_m, 1e-12);
        EXPECT_NEAR(actual->t_exit_m, segment.t_exit_m, 1e-12);
        previous_exit = actual->t_exit_m;
    }
    EXPECT_FALSE(ray.next());
    EXPECT_FALSE(ray.next());
    EXPECT_DOUBLE_EQ(previous_exit, std::hypot(
        end[0] - origin[0], end[1] - origin[1], end[2] - origin[2]));
}

TEST(VoxelDDA, HandCalculatedRayWithShortCrossing) {
    // 上一课的手算例子。L = 0.6 m，d = (2/3, 1/3, -2/3)。
    // 首次 tMax = (0.15, 0.24, 0.225)，tDelta = (0.30, 0.60, 0.30)。
    // 射线依次穿过 +X、-Z、+Y、+X、-Z，第三格内只走了 1.5 cm。
    expectPath({0.10, 0.12, 0.15}, {0.50, 0.32, -0.25}, 0.20, {
        {{0, 0,  0}, 0.000, 0.150},
        {{1, 0,  0}, 0.150, 0.225},
        {{1, 0, -1}, 0.225, 0.240},
        {{1, 1, -1}, 0.240, 0.450},
        {{2, 1, -1}, 0.450, 0.525},
        {{2, 1, -2}, 0.525, 0.600},
    });
}

TEST(VoxelDDA, ZeroLengthAndSameVoxel) {
    expectPath({1, 0, -2}, {1, 0, -2}, 1.0, {});
    expectPath({-0.9, 0.1, 0.5}, {-0.6, 0.5, 0.5}, 1.0, {
        {{-1, 0, 0}, 0.0, 0.5},
    });
}

TEST(VoxelDDA, NegativeDirectionFromFaceAndParallelToTwoPlanes) {
    // X 从 0.6 朝负方向走，最先进入 [0.4,0.6)。Y、Z 刚好落在网格面上，
    // 整段都保持在索引 -1 和 0。终点 x=0 只接触负侧邻格，不进入它。
    expectPath({0.6, -0.2, 0}, {0, -0.2, 0}, 0.2, {
        {{2, -1, 0}, 0.0, 0.2},
        {{1, -1, 0}, 0.2, 0.4},
        {{0, -1, 0}, 0.4, 0.6},
    });
}

TEST(VoxelDDA, PositiveDirectionStopsAtFace) {
    // 端点 x=1 按 floor 属于第 1 格，但在该格内走过的距离为零。
    expectPath({-1.25, 0.5, 0.5}, {1, 0.5, 0.5}, 1.0, {
        {{-2, 0, 0}, 0.00, 0.25},
        {{-1, 0, 0}, 0.25, 1.25},
        {{ 0, 0, 0}, 1.25, 2.25},
    });
}

TEST(VoxelDDA, EdgeAndCornerAdvanceAllTiedAxes) {
    const double diagonal = std::sqrt(2.0);
    expectPath({0.5, 0.5, 0.5}, {1.5, -0.5, 0.5}, 1.0, {
        {{0,  0, 0}, 0.0, 0.5 * diagonal},
        {{1, -1, 0}, 0.5 * diagonal, diagonal},
    });
    const double space_diagonal = std::sqrt(3.0);
    expectPath({0, 0, 0}, {2, 2, 2}, 1.0, {
        {{0, 0, 0}, 0.0, space_diagonal},
        {{1, 1, 1}, space_diagonal, 2.0 * space_diagonal},
    });
}

TEST(VoxelDDA, TranslatingDiagonalByWholeCellsPreservesEdgeCrossings) {
    // 射线在 XY 平面沿对角线走。只把 X 坐标平移 100 个体素，
    // 20.7/0.2 和 20.1/0.2 相减时的舍入误差不应导致额外的穿棱邻格。
    const double h = 0.1 * std::sqrt(2.0);
    expectPath({20.1, 0.1, 0.1}, {20.7, 0.7, 0.1}, 0.2, {
        {{100, 0, 0}, 0,     h},
        {{101, 1, 0}, h,     3 * h},
        {{102, 2, 0}, 3 * h, 5 * h},
        {{103, 3, 0}, 5 * h, 6 * h},
    });
}

TEST(VoxelDDA, NearCornerStillVisitsTheThinInterval) {
    // Y 比 X 早一点点过界，不能简单用固定的 1e-6 米把两次过界合并。
    VoxelDDA ray({0, 0, 0}, {1.5, 1.5 + 1e-9, 0}, 1.0);
    ASSERT_TRUE(ray.next());
    const auto thin = ray.next();
    ASSERT_TRUE(thin);
    EXPECT_EQ(thin->index, (Index{0, 1, 0}));
    EXPECT_GT(thin->t_exit_m - thin->t_enter_m, 0.0);
    EXPECT_LT(thin->t_exit_m - thin->t_enter_m, 1e-9);
    ASSERT_TRUE(ray.next());
    EXPECT_FALSE(ray.next());
}

TEST(VoxelDDA, LongRayDoesNotSplitRepeatedEdgeCrossings) {
    // X 速度是 Y 的 3 倍。每次过 Y 面都恰好同时过一个 X 面，
    // 因此每个 X 索引只应出现一次，包括走了几万格以后的交点。
    VoxelDDA ray({0.5, 0.5, 0.5}, {30000.5, 10000.5, 0.5}, 1.0);
    for (int x = 0; x <= 30000; ++x) {
        const auto interval = ray.next();
        ASSERT_TRUE(interval);
        ASSERT_EQ(interval->index, (Index{x, (x + 1) / 3, 0}));
    }
    EXPECT_FALSE(ray.next());
}

TEST(VoxelDDA, RejectsInvalidInputsBeforeTraversal) {
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (double r : {0.0, -0.1, inf, nan})
        EXPECT_THROW(VoxelDDA({}, {1, 1, 1}, r), std::invalid_argument);
    for (double invalid : {nan, inf, -inf}) {
        for (std::size_t axis = 0; axis < 3; ++axis) {
            Point p{};
            p[axis] = invalid;
            EXPECT_THROW(VoxelDDA(p, {}, 1.0), std::invalid_argument);
            EXPECT_THROW(VoxelDDA({}, p, 1.0), std::invalid_argument);
        }
    }
    EXPECT_THROW(VoxelDDA({1e10, 0, 0}, {}, 1.0), std::out_of_range);
    EXPECT_THROW(VoxelDDA({}, {-1e10, 0, 0}, 1.0), std::out_of_range);
}

// 独立几何对照。枚举测试空间中的每个立方体，直接求线段和它的相交区间。
// 射线写成 O + u*(P-O)，u 是 [0,1] 内的比例。每个轴给出一段允许的 u，
// 三段求交集后，乘整段长度换回米。这里不使用 DDA 的任何步进状态。
std::vector<VoxelInterval> intersectBoxes(
    const Point & origin, const Point & end, double r) {
    const double length = std::hypot(
        end[0] - origin[0], end[1] - origin[1], end[2] - origin[2]);
    if (length == 0.0) return {};

    std::vector<VoxelInterval> result;
    for (int x = -3; x <= 3; ++x) {
        for (int y = -3; y <= 3; ++y) {
            for (int z = -3; z <= 3; ++z) {
                const Index index{x, y, z};
                double enter = 0.0, exit = 1.0;
                for (int a = 0; a < 3; ++a) {
                    const double lo = index[a] * r;
                    const double hi = (index[a] + 1) * r;
                    const double delta = end[a] - origin[a];
                    if (delta == 0.0) {
                        if (origin[a] < lo || origin[a] >= hi) {
                            exit = 0.0;
                            break;
                        }
                        continue;
                    }
                    const double u0 = (lo - origin[a]) / delta;
                    const double u1 = (hi - origin[a]) / delta;
                    enter = std::max(enter, std::min(u0, u1));
                    exit = std::min(exit, std::max(u0, u1));
                }
                if (enter < exit)
                    result.push_back({index, enter * length, exit * length});
            }
        }
    }
    std::sort(result.begin(), result.end(), [](const auto & a, const auto & b) {
        return a.t_enter_m < b.t_enter_m;
    });
    return result;
}

TEST(VoxelDDA, MatchesIndependentBoxIntersectionsInBothDirections) {
    // 固定种子便于复现。坐标位于 [-3r,3r]，以 1/8 格为单位取样，覆盖整格边界、
    // 负坐标和各方向组合。选二进制可精确表示的 r，避免对照算法自身引入小数误差。
    std::mt19937 generator(42);
    std::uniform_int_distribution<int> offset(-24, 24);
    for (double r : {0.125, 0.5, 1.0, 2.0}) {
        const auto point = [&]() -> Point {
            return {offset(generator) * r / 8, offset(generator) * r / 8,
                    offset(generator) * r / 8};
        };
        for (int n = 0; n < 256; ++n) {
            const Point a = point(), b = point();
            SCOPED_TRACE(::testing::Message() << "r=" << r << " sample=" << n);
            expectPath(a, b, r, intersectBoxes(a, b, r));
            expectPath(b, a, r, intersectBoxes(b, a, r));
        }
    }
}

}  // namespace
}  // namespace small_point_lio_map_tools
