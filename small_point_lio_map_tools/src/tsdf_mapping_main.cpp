#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "small_point_lio_map_tools/tsdf_mapping_node.hpp"

int main(int argc, char ** argv) {
    
    rclcpp::init(argc, argv);
    rclcpp::spin(
        std::make_shared<small_point_lio_map_tools::TSDFMappingNode>()
    );
    rclcpp::shutdown();
    return 0;
}
