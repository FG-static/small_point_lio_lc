#ifndef SMALL_POINT_LIO_MAP_TOOLS__VOXEL_DDA_HPP_
#define SMALL_POINT_LIO_MAP_TOOLS__VOXEL_DDA_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>

namespace small_point_lio_map_tools {

// 一条射线落在一个体素内的那段线段。三个索引依次为 X、Y、Z，允许为负数。
// 网格原点是 (0,0,0)，边长为 r 时，第 i 格覆盖 [i*r, (i+1)*r)。
// 两个 t 都从原始起点量起，单位为米。相减才是射线在本格内穿行的长度。
struct VoxelInterval {
    std::array<int, 3> index;
    double t_enter_m;
    double t_exit_m;
};

// 三维 DDA（Digital Differential Analyzer，数字微分分析法）。
// 给定同一坐标系下的起点 O 和终点 P，每次 next() 按由近到远的顺序返回一格。
// 只遍历线段 OP 内有正长度的区间。沿网格面走时按上面的半开区间归属，
// 只在棱、顶点或终点处碰到的邻格不计入。回波端点属于哪个格子可单独计算。
// 非正或非有限边长、非有限端点或长度抛出 invalid_argument，索引越界抛出
// out_of_range。有效的零长度线段返回空序列。
//
// 遍历 K 格耗时 O(K)，内部只保存三个轴的状态，无需为整条路径分配数组。
class VoxelDDA {
public:
    // 按 X、Y、Z 排列的空间坐标，单位为米。
    using Point = std::array<double, 3>;

    VoxelDDA(const Point & origin_m, const Point & end_m, double resolution_m) {

        if (!std::isfinite(resolution_m) || resolution_m <= 0.0)
            throw std::invalid_argument("Voxel resolution must be finite and positive");
        // 在坐标转整数索引前直接检查每个分量。仅检查合成的长度可能遗漏 NaN。
        for (std::size_t a = 0; a < axes_.size(); ++a) {

            if (!std::isfinite(origin_m[a]) || !std::isfinite(end_m[a]))
                throw std::invalid_argument("Ray endpoints must be finite");
        }

        // 射线方程 p(t) = O + t*d，d = (P-O)/L 是单位方向，L 是整段长度。
        // 保留真实的米制长度，后面用网格坐标求交时也能直接得到以米计的 t。
        length_m_ = std::hypot(end_m[0] - origin_m[0],
                               end_m[1] - origin_m[1],
                               end_m[2] - origin_m[2]);
        if (!std::isfinite(length_m_))
            throw std::invalid_argument("Ray length must be finite");

        for (std::size_t a = 0; a < axes_.size(); ++a) {

            const double start = gridCoordinate(origin_m[a], resolution_m);
            const double end = gridCoordinate(end_m[a], resolution_m);
            axes_[a] = makeAxis(start, end, length_m_);
        }
    }

    // 例如 while (auto segment = ray.next()) 可以逐格读取 segment->index。
    // 起终点重合时没有正长度区间，第一次调用就返回空值。
    std::optional<VoxelInterval> next() {

        if (t_enter_m_ >= length_m_) return std::nullopt;

        // ① 比较三个候选边界。最小的 t 是射线第一次离开当前体素的位置。
        const auto first = std::min_element(
            axes_.begin(), axes_.end(),
            [](const Axis & a, const Axis & b) { return a.t_max_m < b.t_max_m; });
        const double next_plane_m = first->t_max_m;

        // ② 若最近的面就在终点或更远，当前格已经是最后一格。给 t=L 的
        // 浮点计算留少量相对误差，避免沿射线多走一个只在终点触及的格子。
        const double end_limit_m = length_m_ * (1.0 - kRoundoff);
        const bool at_end = next_plane_m >= end_limit_m;

        // ③ 先记录当前格，再推进状态。最后一格只走到 P，即使下一个面还很远。
        const VoxelInterval interval{
            {axes_[0].index, axes_[1].index, axes_[2].index},
            t_enter_m_, at_end ? length_m_ : next_plane_m};
        t_enter_m_ = interval.t_exit_m;
        if (at_end) return interval;

        // ④ 穿过普通面只动一个轴；穿棱同时动两个轴，穿顶点同时动三个轴。
        // 例如沿 XY 对角线从 (0,0,0) 直接进 (1,1,0)，跳过只接触一个点的邻格。
        // 比较两次求交的误差范围是否相交。先保存上界，因为循环会更新 first 指向的轴。
        const double tie_limit_m = next_plane_m + first->roundoff_m;
        for (auto & axis : axes_) {

            if (axis.t_max_m >= end_limit_m || axis.t_max_m > tie_limit_m + axis.roundoff_m)
                continue;
            axis.index += axis.step;
            ++axis.crossings;
            // 数学上等价于 tMax += tDelta。用首项和已跨过的面数重算这一项，
            // 避免长射线反复累加舍入误差，让本应同时到达的两个面逐渐错开。
            axis.t_max_m = axis.first_crossing_m + axis.crossings * axis.t_delta_m;
        }
        return interval;
    }

private:
    // 每个轴对应一组平行网格面。例如 X 轴对应 x = ..., -r, 0, r, 2r, ...。
    // 连续穿过这组面时，沿射线的交点距离构成等差数列。
    struct Axis {
        int index = 0;  // 当前体素在该轴上的索引
        int step = 0;   // 每跨过一个面，索引加 1 或减 1。平行于面时保持 0
        double t_max_m = std::numeric_limits<double>::infinity();  // 下一次交点距离
        double t_delta_m = 0.0;         // 同一组相邻面之间，沿射线前进的距离
        double first_crossing_m = 0.0;  // 该组面的第一次交点距离
        std::size_t crossings = 0;      // 只数这一组面，不包含另外两个轴
        double roundoff_m = 0.0;        // 由该轴坐标精度估算的交点距离误差
    };

    static constexpr double kRoundoff = 8 * std::numeric_limits<double>::epsilon();

    // 用体素边长作单位，所有网格面就落在整数坐标上。比如 0.6 / 0.2 的
    // 浮点结果可能略小于 3，在舍入误差范围内把它还原为 3，再决定边界归属。
    static double gridCoordinate(double position_m, double resolution_m) {

        const double q = position_m / resolution_m;
        const double nearest = std::round(q);
        const double grid = std::abs(q - nearest) <= kRoundoff * std::abs(q) ? nearest : q;
        const double index = std::floor(grid);
        if (index < std::numeric_limits<int>::min() || index > std::numeric_limits<int>::max())
            throw std::out_of_range("Voxel index does not fit in int");
        return grid;
    }

    static Axis makeAxis(double start, double end, double length_m) {

        Axis axis;
        axis.index = static_cast<int>(std::floor(start));
        // 这一维不动，射线不会跨过这组面。tMax 保持正无穷，永远不会先被选中。
        if (start == end) return axis;
        axis.step = end > start ? 1 : -1;

        // 从 x=2r 朝负方向走，刚走出起点就在第 1 格。直接从该格开始，
        // 避免先返回一个进入和离开距离都是 0 的第 2 格。
        if (axis.step < 0 && start == axis.index) --axis.index;

        // 若方向分量为 d_a，则 end-start = L*d_a/r（有符号的格数）。
        // 所以 tDelta = r/|d_a| = L/|end-start|。第一次通常只需走一部分格宽，
        // 正向取当前格右边界 i+1，负向取左边界 i。
        const double boundary = axis.step > 0 ? axis.index + 1.0 : axis.index;
        axis.t_delta_m = length_m / std::abs(end - start);
        axis.first_crossing_m = std::abs(boundary - start) * axis.t_delta_m;
        axis.t_max_m = axis.first_crossing_m;

        // 离网格原点越远，两个大坐标相减得到的小数部分越容易损失精度。
        // 先按坐标量级估计误差（单位为格），再乘每格对应的射线长度换成米。
        // 这样可以识别平移后的同一次穿棱，又不必用固定距离吞掉短的真实穿行段。
        axis.roundoff_m = kRoundoff * std::max(std::abs(start), std::abs(end)) * axis.t_delta_m;
        return axis;
    }

    std::array<Axis, 3> axes_;  // 下标 0/1/2 分别管理 X/Y/Z 的边界交点
    double length_m_ = 0.0;
    double t_enter_m_ = 0.0;   // 上一格的出口也是当前格的入口
};

}  // namespace small_point_lio_map_tools

#endif  // SMALL_POINT_LIO_MAP_TOOLS__VOXEL_DDA_HPP_
