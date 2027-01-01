#include "small_point_lio_map_tools/tsdf_surface.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace small_point_lio_map_tools {
namespace {

TEST(TsdfSurface, WallBetweenTwoBlocksInterpolatesAwayFromBothCenters) {
    TsdfBlockHash map;
    // 中心 x=1.50 和 1.70 分属块 0、1。权重已在融合时使用，求零点不再加权。
    map.touch({7, 3, 2}) = {0.06F, 20.0F};
    map.touch({8, 3, 2}) = {-0.14F, 1.0F};
    const auto points = extractTsdfSurface(map, 0.2);
    ASSERT_EQ(points.size(), 1u);
    EXPECT_NEAR(points[0][0], 1.56, 1e-7);
    EXPECT_NEAR(points[0][1], 0.70, 1e-7);
    EXPECT_NEAR(points[0][2], 0.50, 1e-7);
    EXPECT_EQ(map.blockCount(), 2u);
    EXPECT_EQ(map.voxelCount(), 2u);
}

TEST(TsdfSurface, AllAxesAcrossNegativeBlockBoundaries) {
    TsdfBlockHash map;
    map.touch({-1, -1, -1}) = {-1, 1};
    map.touch({0, -1, -1}) = {3, 1};
    map.touch({-1, 0, -1}) = {1, 1};
    map.touch({-1, -1, 0}) = {3, 1};
    auto points = extractTsdfSurface(map, 1.0);
    std::sort(points.begin(), points.end());
    const std::vector<SurfacePoint> expected{
        {-0.5, -0.5, -0.25}, {-0.5, 0.0, -0.5}, {-0.25, -0.5, -0.5}};
    EXPECT_EQ(points, expected);
}

TEST(TsdfSurface, SameSignMissingAndUnobservedNeighborsDoNotCreatePoints) {
    TsdfBlockHash map;
    EXPECT_TRUE(extractTsdfSurface(map, 0.2).empty());
    map.touch({7, 0, 0}) = {0.01F, 1};
    map.touch({7, 1, 0}) = {0.02F, 1};
    map.touch({7, 0, 1}) = {-0.02F, 0};
    map.touch({7, 2, 0});  // 刚分配，默认距离和权重都为 0。
    EXPECT_EQ(map.find({8, 0, 0}), nullptr);  // 邻块不存在
    EXPECT_EQ(map.find({6, 0, 0}), nullptr);  // 块存在，位置未激活
    EXPECT_TRUE(extractTsdfSurface(map, 0.2).empty());
    EXPECT_EQ(map.voxelCount(), 4u);
    EXPECT_EQ(map.blockCount(), 1u);
}

TEST(TsdfSurface, ExactZeroIsOwnedByTheCenterOnlyOnce) {
    TsdfBlockHash map;
    map.touch({-1, 0, 0}) = {1, 1};
    map.touch({0, 0, 0}) = {0, 1};
    map.touch({1, 0, 0}) = {-1, 1};
    map.touch({0, 1, 0}) = {-0.0F, 1};
    map.touch({0, 0, 1}) = {1, 1};
    auto points = extractTsdfSurface(map, 1);
    std::sort(points.begin(), points.end());
    EXPECT_EQ(points, (std::vector<SurfacePoint>{{0.5, 0.5, 0.5}, {0.5, 1.5, 0.5}}));
}

TEST(TsdfSurface, InvalidSamplesAndIndexLimitAreHandled) {
    TsdfBlockHash map;
    const int last = std::numeric_limits<int>::max();
    map.touch({last, 0, 0}) = {1, 1};
    map.touch({last, 1, 0}) = {-1, std::numeric_limits<float>::infinity()};
    map.touch({last, 0, 1}) = {std::numeric_limits<float>::quiet_NaN(), 1};
    EXPECT_TRUE(extractTsdfSurface(map, 1).empty());
    EXPECT_THROW(extractTsdfSurface(map, 0), std::invalid_argument);
}

// 用已知解析曲面直接生成体素中心的距离，隔离雷达采样、配准和多帧融合误差。
template <typename Distance>
TsdfBlockHash sampleField(double r, Distance distance) {
    TsdfBlockHash map;
    for (int i = -6; i < 6; ++i)
        for (int j = -6; j < 6; ++j)
            for (int k = -6; k < 6; ++k) {
                const double d = distance((i + 0.5) * r, (j + 0.5) * r, (k + 0.5) * r);
                if (std::abs(d) <= 0.4)
                    map.touch({i, j, k}) = {static_cast<float>(d), 1};
            }
    return map;
}

TEST(TsdfSurface, HorizontalPlaneHasOnePointPerColumn) {
    const auto map = sampleField(0.2, [](double, double, double z) { return 0.064 - z; });
    const auto points = extractTsdfSurface(map, 0.2);
    ASSERT_EQ(points.size(), 12u * 12u);
    for (const auto & p : points) EXPECT_NEAR(p[2], 0.064, 1e-7);
}

TEST(TsdfSurface, ObliquePlanePreservesSubVoxelPosition) {
    const auto plane = [](double x, double y, double z) {
        return (x + 2 * y - 3 * z - 0.17) / std::sqrt(14.0);
    };
    const auto points = extractTsdfSurface(sampleField(0.2, plane), 0.2);
    ASSERT_GT(points.size(), 144u);
    for (const auto & p : points)
        EXPECT_NEAR(plane(p[0], p[1], p[2]), 0.0, 1e-7);
}

TEST(TsdfSurface, SphereMatchesIndependentRadialErrors) {
    const auto sphere = [](double x, double y, double z) {
        return std::hypot(x, y, z) - 0.43;
    };
    // 参考值由独立的一维截面计算得到。固定 x、y 后逐段求 sqrt(x²+y²+z²)-R
    // 的线性插值零点，利用球对称性将 Z 向交点数乘 3。误差是 |点到球心的距离-R|。
    // 两次采样经过的边不同，细网格的平均误差降低，最大误差却可能升高。
    const auto check = [&](double r, std::size_t count, double mean_m, double max_m) {
        const auto points = extractTsdfSurface(sampleField(r, sphere), r);
        ASSERT_EQ(points.size(), count);
        double sum = 0.0, maximum = 0.0;
        for (const auto & p : points) {
            const double error = std::abs(sphere(p[0], p[1], p[2]));
            maximum = std::max(maximum, error);
            sum += error;
        }
        EXPECT_NEAR(sum / count, mean_m, 1e-8);
        EXPECT_NEAR(maximum, max_m, 1e-8);
    };
    check(0.2, 72, 0.001659402, 0.001810169);
    check(0.1, 312, 0.000798818, 0.002266522);
}

}  // namespace
}  // namespace small_point_lio_map_tools
