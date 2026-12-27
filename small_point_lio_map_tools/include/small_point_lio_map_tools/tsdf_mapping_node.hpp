#ifndef SMALL_POINT_LIO_MAP_TOOLS__TSDF_MAPPING_NODE_HPP_
#define SMALL_POINT_LIO_MAP_TOOLS__TSDF_MAPPING_NODE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/timer.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace small_point_lio_map_tools {

// 以 odom 原点为网格原点。每个轴的索引 i 覆盖 [i*r, (i+1)*r)，r 是体素边长。
struct VoxelKey {
    int x;
    int y;
    int z;
    bool operator==(const VoxelKey & other) const noexcept;
};

struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey & key) const noexcept;
};

// 一个体素里融合后的截断有符号距离。distance > 0 表示中心在表面前方。
struct TsdfVoxel {
    float distance{0.0F};
    float weight{0.0F};
};

class TSDFMappingNode final : public rclcpp::Node {
public:
    explicit TSDFMappingNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    using CloudMsg = sensor_msgs::msg::PointCloud2;
    using OdomMsg = nav_msgs::msg::Odometry;

    // 每个被回波端点命中过的体素只存一次。集合外的空间仍是未知的。
    std::unordered_set<VoxelKey, VoxelKeyHash> occupied_voxels_;
    std::unordered_set<VoxelKey, VoxelKeyHash> free_voxels_;
    std::unordered_map<VoxelKey, TsdfVoxel, VoxelKeyHash> tsdf_voxels_;
    static constexpr double kDefaultResolution = 0.20;
    static constexpr double kDefaultTruncationDistance = 0.40;
    float resolution_{kDefaultResolution};
    float truncation_distance_{kDefaultTruncationDistance};

    // 两次地图发布之间只保留最后一帧有效点云的时间和坐标系，所有帧都会参与累积。
    std::optional<std_msgs::msg::Header> pending_map_header_;
    rclcpp::TimerBase::SharedPtr publish_occupied_timer_;
    rclcpp::TimerBase::SharedPtr publish_free_timer_;
    rclcpp::TimerBase::SharedPtr publish_surface_timer_;

    rclcpp::Subscription<CloudMsg>::SharedPtr cloud_sub_;
    rclcpp::Subscription<OdomMsg>::SharedPtr odom_sub_;

    rclcpp::Publisher<CloudMsg>::SharedPtr occupied_voxels_pub_;
    rclcpp::Publisher<CloudMsg>::SharedPtr free_voxels_pub_;
    rclcpp::Publisher<CloudMsg>::SharedPtr surface_voxels_pub_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    std::string cloud_topic_{"/cloud_registered"};
    std::string odom_topic_{"/Odometry"};
    std::string odom_frame_{"odom"};
    std::string base_frame_{"base_link"};
    std::string lidar_frame_{"livox_frame"};
    std::string occupied_voxels_topic_{"/tsdf/occupied_cloud"};
    std::string free_voxels_topic_{"/tsdf/free_cloud"};
    std::string surface_voxels_topic_{"/tsdf/surface_cloud"};

    void loadParams();
    void integrateTsdf(
        const std::array<double, 3> & origin,
        const std::array<double, 3> & hit);
    void publishCloud(
        rclcpp::Publisher<CloudMsg>::SharedPtr pub,
        const std::unordered_set<VoxelKey, VoxelKeyHash> & voxels);
    void publishSurfaceCloud();

    std::int64_t stampToNanoseconds(const rclcpp::Time &stamp) const;

    void onCloud(const CloudMsg::ConstSharedPtr msg);
    void onOdom(const OdomMsg::ConstSharedPtr msg);
};

}  // namespace small_point_lio_map_tools

#endif  // SMALL_POINT_LIO_MAP_TOOLS__TSDF_MAPPING_NODE_HPP_
