#ifndef SMALL_POINT_LIO_MAP_TOOLS__TSDF_SURFACE_HPP_
#define SMALL_POINT_LIO_MAP_TOOLS__TSDF_SURFACE_HPP_

#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "small_point_lio_map_tools/tsdf_block_hash.hpp"

namespace small_point_lio_map_tools {

// 三个分量依次为地图坐标系下的 x、y、z，单位为米。交点可能落在两个体素中心
// 之间，必须保留浮点坐标。若转回 VoxelKey，插值得到的格内位置就丢失了。
using SurfacePoint = std::array<double, 3>;

// 从融合后的距离场 D 中提取 D=0 的点。每次只看相邻中心的连线，不需要原始射线。
// 这里得到的是无序点集，点与点之间没有三角形连接关系。
[[nodiscard]] inline std::vector<SurfacePoint> extractTsdfSurface(
    const TsdfBlockHash & map, double resolution_m) {
        
    if (!std::isfinite(resolution_m) || resolution_m <= 0.0)
        throw std::invalid_argument("Voxel resolution must be finite and positive");

    // 未观测的格子也可能有默认距离 0，只有正权重、有限的样本才能参与求交。
    const auto observed = [](const TsdfVoxel & voxel) {
        return voxel.weight > 0.0F && std::isfinite(voxel.weight) &&
               std::isfinite(voxel.distance);
    };

    std::vector<SurfacePoint> points;
    map.forEachVoxel([&](const VoxelKey & key, const TsdfVoxel & a) {
        if (!observed(a)) return;
        const SurfacePoint center_a{
            (key.x + 0.5) * resolution_m,
            (key.y + 0.5) * resolution_m,
            (key.z + 0.5) * resolution_m};

        // 零值中心由它自己输出一次。相邻的边不再输出这个端点，两个端点都为零
        // 时也只保留各自的中心，避免对一整条零值边求唯一交点时出现 0/0。
        const double da = a.distance;
        if (da == 0.0) {
            
            points.push_back(center_a);
            return;
        }

        // 只沿 +X、+Y、+Z 查找 B。反向的三条边会由索引更小的邻居负责，
        // 所以一条边只访问一次。axis 同时标识变化的索引分量和待插值的坐标分量。
        for (std::size_t axis = 0; axis < 3; ++axis) {
            
            VoxelKey neighbor = key;
            int & index = axis == 0 ? neighbor.x : (axis == 1 ? neighbor.y : neighbor.z);
            if (index == std::numeric_limits<int>::max()) continue;
            ++index;
            const TsdfVoxel * b = map.find(neighbor);
            if (!b || !observed(*b)) continue;

            // 仅严格异号时，线段内部才存在唯一零点。直接比较符号也能避免
            // 两个很小的 float 相乘下溢成零，导致漏检。
            const double db = b->distance;
            if (db == 0.0 || (da > 0.0) == (db > 0.0)) continue;

            // 从 A 到 B 走过比例 alpha，线性模型给出 D = da + alpha*(db-da)。
            // 令 D=0 得 alpha=da/(da-db)。两端异号保证 0<alpha<1。
            // 例如 +0.06 和 -0.14 对应 0.3，边长 0.20 m 时从 A 前进 0.06 m。
            // 因为 B 仅在当前轴上比 A 多一格，其他两个坐标直接沿用 A 的值。
            const double alpha = da / (da - db);
            SurfacePoint crossing = center_a;
            crossing[axis] += alpha * resolution_m;
            points.push_back(crossing);
        }
    });
    return points;
}

}  // namespace small_point_lio_map_tools

#endif  // SMALL_POINT_LIO_MAP_TOOLS__TSDF_SURFACE_HPP_
