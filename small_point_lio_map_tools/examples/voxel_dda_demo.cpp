#include "small_point_lio_map_tools/voxel_dda.hpp"

#include <iomanip>
#include <iostream>

// 单条射线的手算示例。可以直接修改起点、终点和体素边长，观察遍历顺序。
// 在工作区根目录单独编译，无需启动 ROS：
// g++ -std=c++17 -Ismall_point_lio_map_tools/include small_point_lio_map_tools/examples/voxel_dda_demo.cpp -o /tmp/voxel_dda_demo
int main() {

    using small_point_lio_map_tools::VoxelDDA;
    const VoxelDDA::Point origin_m{0.10, 0.12, 0.15};
    const VoxelDDA::Point end_m{0.50, 0.32, -0.25};
    const double resolution_m = 0.20;
    VoxelDDA ray(origin_m, end_m, resolution_m);

    std::cout << "  ix  iy  iz     enter (m)    exit (m)    length (m)\n"
              << std::fixed << std::setprecision(6);
    while (const auto segment = ray.next()) {

        const auto & [ix, iy, iz] = segment->index;
        // 这里的长度是沿射线的实际穿行距离。第三格只擦过一个角，长度为 0.015 m。
        const double length_m = segment->t_exit_m - segment->t_enter_m;
        std::cout << std::setw(4) << ix << std::setw(4) << iy << std::setw(4) << iz
                  << std::setw(14) << segment->t_enter_m
                  << std::setw(12) << segment->t_exit_m
                  << std::setw(14) << length_m << '\n';
    }
}
