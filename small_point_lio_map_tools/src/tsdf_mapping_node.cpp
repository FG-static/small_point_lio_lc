#include "small_point_lio_map_tools/tsdf_mapping_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <rclcpp/duration.hpp>
#include <tf2/exceptions.hpp>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/qos_overriding_options.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "small_point_lio_map_tools/tsdf_surface.hpp"
#include "small_point_lio_map_tools/voxel_dda.hpp"
#include "tf2/exceptions.h"

namespace small_point_lio_map_tools {

namespace {

// PointCloud2 迭代器按 point_step 连续前进。检查前端的紧凑行布局，避免把行尾
// 填充当作点，或在字段越界、消息截断时读出错误坐标。
bool hasValidXYZLayout(const sensor_msgs::msg::PointCloud2 & cloud) {

    if (cloud.is_bigendian || cloud.point_step % alignof(float) != 0 ||
        cloud.row_step != static_cast<std::size_t>(cloud.width) * cloud.point_step ||
        cloud.data.size() != static_cast<std::size_t>(cloud.height) * cloud.row_step)
        return false;

    for (const char * name : {"x", "y", "z"}) {

        const auto field = std::find_if(
            cloud.fields.begin(), cloud.fields.end(),
            [name](const auto & f) { return f.name == name; });
        if (field == cloud.fields.end() ||
            field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
            field->count != 1 || field->offset % alignof(float) != 0 ||
            field->offset + sizeof(float) > cloud.point_step)
            return false;
    }
    return true;
}

bool voxelIndex(float coordinate, float resolution, int & index) {

    // 负数也要向下取整，例如 -0.01 m 在原点左边，属于 -1 号体素。
    const double cell = std::floor(coordinate / resolution);
    if (!std::isfinite(cell) || cell < std::numeric_limits<int>::min() ||
        cell > std::numeric_limits<int>::max())
        return false;
    index = static_cast<int>(cell);
    return true;
}

// 三类地图共用 XYZ 格式。每个点占 16 字节，x、y、z 从偏移 0、4、8 开始，
// 最后 4 字节为填充。空地图也保留字段和 height=1，供订阅者清掉上一次的结果。
sensor_msgs::msg::PointCloud2 makeXYZCloud(
    const std_msgs::msg::Header & header, std::size_t count) {
        
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = header;
    cloud.height = 1;
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(count);
    return cloud;
}

}  // namespace

bool VoxelKey::operator==(const VoxelKey & other) const noexcept {

    return x == other.x && y == other.y && z == other.z;
}

std::size_t VoxelKeyHash::operator()(const VoxelKey & key) const noexcept {

    // 三个轴分别乘不同的常数再异或。哈希值只用于选桶，碰撞时按完整坐标判等。
    std::size_t h = static_cast<std::size_t>(key.x) * 7385603u;
    h ^= static_cast<std::size_t>(key.y) * 19349663u;
    h ^= static_cast<std::size_t>(key.z) * 83492791u;
    return h;
}

TSDFMappingNode::TSDFMappingNode(const rclcpp::NodeOptions & options)
    : rclcpp::Node("tsdf_mapping_node", options) {

    loadParams();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 保留最近一份完整地图，便于回放暂停后再打开 RViz 查看。
    occupied_voxels_pub_ = create_publisher<CloudMsg>(
        occupied_voxels_topic_, rclcpp::QoS(1).reliable().transient_local());
    publish_occupied_timer_ = create_wall_timer(
        std::chrono::milliseconds(200),
        [this]() {

            publishCloud(occupied_voxels_pub_, occupied_voxels_);
        });
    free_voxels_pub_ = create_publisher<CloudMsg>(
        free_voxels_topic_, rclcpp::QoS(1).reliable().transient_local());
    publish_free_timer_ = create_wall_timer(
        std::chrono::milliseconds(200),
        [this]() {

            publishCloud(free_voxels_pub_, free_voxels_);
        });
    surface_voxels_pub_ = create_publisher<CloudMsg>(
        surface_voxels_topic_, rclcpp::QoS(1).reliable().transient_local());
    publish_surface_timer_ = create_wall_timer(
        std::chrono::milliseconds(200),
        [this]() {

            publishSurfaceCloud();
        });

    // 默认兼容 best_effort 传感器流。回放超大点云时可与可靠发布端配对启用重传。
    rclcpp::SubscriptionOptions cloud_options;
    cloud_options.qos_overriding_options = rclcpp::QosOverridingOptions{
        rclcpp::QosPolicyKind::Reliability};
    cloud_sub_ = create_subscription<CloudMsg>(
        cloud_topic_,
        rclcpp::SensorDataQoS(),
        std::bind(&TSDFMappingNode::onCloud, this, std::placeholders::_1),
        cloud_options);

    odom_sub_ = create_subscription<OdomMsg>(
        odom_topic_,
        rclcpp::SensorDataQoS(),
        std::bind(&TSDFMappingNode::onOdom, this, std::placeholders::_1));

    RCLCPP_INFO(
        get_logger(),
        "TSDF mapping input: cloud=%s odom=%s odom_frame=%s "
        "base_frame=%s lidar_frame=%s occupied_cloud=%s surface_cloud=%s "
        "resolution=%.3f m truncation=%.3f m",
        cloud_topic_.c_str(),
        odom_topic_.c_str(),
        odom_frame_.c_str(),
        base_frame_.c_str(),
        lidar_frame_.c_str(),
        occupied_voxels_topic_.c_str(),
        surface_voxels_topic_.c_str(),
        resolution_,
        truncation_distance_);
}

void TSDFMappingNode::loadParams() {

    cloud_topic_ = declare_parameter<std::string>("cloud_topic", cloud_topic_);
    odom_topic_ = declare_parameter<std::string>("odom_topic", odom_topic_);
    odom_frame_ = declare_parameter<std::string>("odom_frame", odom_frame_);
    base_frame_ = declare_parameter<std::string>("base_frame", base_frame_);
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", lidar_frame_);
    occupied_voxels_topic_ = declare_parameter<std::string>(
        "occupied_voxels_topic", occupied_voxels_topic_);
    free_voxels_topic_ = declare_parameter<std::string>(
        "free_voxels_topic", free_voxels_topic_);
    surface_voxels_topic_ = declare_parameter<std::string>(
        "surface_voxels_topic", surface_voxels_topic_);
    resolution_ = static_cast<float>(declare_parameter<double>("resolution", kDefaultResolution));
    truncation_distance_ = static_cast<float>(
        declare_parameter<double>("truncation_distance", kDefaultTruncationDistance));

    if (!std::isfinite(resolution_) || resolution_ <= 0.0F) {

        RCLCPP_WARN(get_logger(), "Invalid resolution, using %.2f m", kDefaultResolution);
        resolution_ = kDefaultResolution;
    }
    if (!std::isfinite(truncation_distance_) || truncation_distance_ <= 0.0F) {

        RCLCPP_WARN(
            get_logger(), "Invalid truncation_distance, using %.2f m",
            kDefaultTruncationDistance);
        truncation_distance_ = kDefaultTruncationDistance;
    }
    if (occupied_voxels_topic_.empty()) occupied_voxels_topic_ = "/tsdf/occupied_cloud";
    if (free_voxels_topic_.empty()) free_voxels_topic_ = "/tsdf/free_cloud";
    if (surface_voxels_topic_.empty()) surface_voxels_topic_ = "/tsdf/surface_cloud";
    if (cloud_topic_.empty()) cloud_topic_ = "/cloud_registered";
    if (odom_topic_.empty()) odom_topic_ = "/Odometry";
    if (odom_frame_.empty()) odom_frame_ = "odom";
    if (base_frame_.empty()) base_frame_ = "base_link";
    if (lidar_frame_.empty()) lidar_frame_ = "livox_frame";
}

std::int64_t TSDFMappingNode::stampToNanoseconds(
    const rclcpp::Time &stamp
) const {

    return stamp.nanoseconds();
}

void TSDFMappingNode::onCloud(const CloudMsg::ConstSharedPtr msg) {

    if (!msg || msg->data.empty() || msg->width == 0 || msg->height == 0) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring empty registered cloud");
        return;
    }

    if (msg->header.frame_id != odom_frame_) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring cloud in frame '%s'; expected '%s'",
            msg->header.frame_id.c_str(),
            odom_frame_.c_str());
        return;
    }

    if (!hasValidXYZLayout(*msg)) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring cloud with invalid layout, expected packed rows and FLOAT32 x/y/z");
        return;
    }
    if (msg->header.stamp.sec < 0) return;

    // /cloud_registered 已经在 odom 系中，直接用回波端点确定占据体素。
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

    // 查不到雷达原点时退回端点占据，不发射线。
    bool have_lidar_origin = false;
    VoxelDDA::Point origin{0.0, 0.0, 0.0};
    try {
        const auto lidar_tf = tf_buffer_->lookupTransform(
            odom_frame_, lidar_frame_, msg->header.stamp,
            rclcpp::Duration::from_seconds(0.05));
        origin = {
            lidar_tf.transform.translation.x,
            lidar_tf.transform.translation.y,
            lidar_tf.transform.translation.z};
        have_lidar_origin = true;
    } catch (const tf2::TransformException & error) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "No lidar TF at cloud stamp, skipping rays: %s", error.what());
    }

    std::size_t valid_count = 0;
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {

        VoxelDDA::Point hit{*iter_x, *iter_y, *iter_z};

        VoxelKey hit_key;
        if (!voxelIndex(*iter_x, resolution_, hit_key.x) ||
            !voxelIndex(*iter_y, resolution_, hit_key.y) ||
            !voxelIndex(*iter_z, resolution_, hit_key.z))
            continue;
        occupied_voxels_.insert(hit_key);
        free_voxels_.erase(hit_key);

        if (have_lidar_origin) {
            try {

                VoxelDDA ray(origin, hit, resolution_);
                while (const auto segment = ray.next()) {

                    VoxelKey key{
                        segment->index[0], segment->index[1], segment->index[2]};
                    // 命中格保持占据，射线只把到达终点前穿过的格子标成自由。
                    if (key == hit_key) continue;
                    if (occupied_voxels_.count(key) == 0) free_voxels_.insert(key);
                }
                integrateTsdf(origin, hit);
            } catch (const std::exception &) {

            }
        }

        ++valid_count;
    }

    if (valid_count == 0) return;
    pending_map_header_ = msg->header;
    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "cloud stamp=%.3f valid=%zu occupied_voxels=%zu tsdf_voxels=%zu tsdf_blocks=%zu",
        stampToNanoseconds(msg->header.stamp) * 1e-9, valid_count,
        occupied_voxels_.size(), tsdf_map_.voxelCount(), tsdf_map_.blockCount());
}

// 计算 s = ||P - O|| - (C - O) * d
void TSDFMappingNode::integrateTsdf(
    const std::array<double, 3> & origin,
    const std::array<double, 3> & hit) {

    // ||P - O||
    const double dx = hit[0] - origin[0];
    const double dy = hit[1] - origin[1];
    const double dz = hit[2] - origin[2];
    const double length = std::hypot(dx, dy, dz);
    if (!(length > 1e-6)) return;

    // 射线走到命中点后方一个截断距离，只更新表面附近的体素。
    const std::array<double, 3> direction{dx / length, dy / length, dz / length}; // d
    const std::array<double, 3> ray_end{
        hit[0] + truncation_distance_ * direction[0],
        hit[1] + truncation_distance_ * direction[1],
        hit[2] + truncation_distance_ * direction[2]};

    VoxelDDA ray(origin, ray_end, resolution_);
    while (const auto segment = ray.next()) {

        const VoxelKey key{
            segment->index[0], segment->index[1], segment->index[2]};
        // C
        const double center_x = (static_cast<double>(key.x) + 0.5) * resolution_;
        const double center_y = (static_cast<double>(key.y) + 0.5) * resolution_;
        const double center_z = (static_cast<double>(key.z) + 0.5) * resolution_;
        // (C - O) * d
        const double projection =
            (center_x - origin[0]) * direction[0] +
            (center_y - origin[1]) * direction[1] +
            (center_z - origin[2]) * direction[2];
        const double sdf = length - projection; // s = ||P - O|| - (C - O) * d
        if (std::abs(sdf) > truncation_distance_) continue;

        auto & voxel = tsdf_map_.touch(key);
        const float measurement = static_cast<float>(sdf);
        const float new_weight = voxel.weight + 1.0F;
        // 乘权重以实现多次均值统计出稳定结果的效果
        voxel.distance = (voxel.distance * voxel.weight + measurement) / new_weight;
        voxel.weight = new_weight;
    }
}

void TSDFMappingNode::publishSurfaceCloud() {
    
    if (!pending_map_header_) return;

    // 从整张块哈希地图提取交点。零交叉有可能为空，例如只有单侧观测时，
    // 仍应发布本次的空快照，不能把上一张有表面的地图一直留给订阅者。
    const auto points = extractTsdfSurface(tsdf_map_, resolution_);
    auto cloud = makeXYZCloud(*pending_map_header_, points.size());
    if (!points.empty()) {
        
        // xyz 指向当前点的 x，从这里起的三个连续 float 依次写入 x、y、z。
        // 只在写 ROS 消息时转成 FLOAT32，保留交点在体素内部的偏移。
        sensor_msgs::PointCloud2Iterator<float> xyz(cloud, "x");
        for (const auto & point : points) {
            
            xyz[0] = static_cast<float>(point[0]);
            xyz[1] = static_cast<float>(point[1]);
            xyz[2] = static_cast<float>(point[2]);
            ++xyz;
        }
    }
    surface_voxels_pub_->publish(cloud);
}

void TSDFMappingNode::publishCloud(
    rclcpp::Publisher<CloudMsg>::SharedPtr pub,
    const std::unordered_set<VoxelKey, VoxelKeyHash> & voxels) {

    if (!pending_map_header_) return;

    auto cloud = makeXYZCloud(*pending_map_header_, voxels.size());
    // 空数组没有第一个点，不能在其上构造 PointCloud2Iterator。
    if (!voxels.empty()) {
        
        sensor_msgs::PointCloud2Iterator<float> xyz(cloud, "x");
        for (const auto & key : voxels) {
            
            // 占据图和自由空间图仍按格子显示，每格用它的几何中心表示。
            xyz[0] = (key.x + 0.5F) * resolution_;
            xyz[1] = (key.y + 0.5F) * resolution_;
            xyz[2] = (key.z + 0.5F) * resolution_;
            ++xyz;
        }
    }
    pub->publish(cloud);
    // 三个定时器共用这份 header，这里不清掉，否则先运行的那个会让其余定时器直接返回。

    // 射线积分才需要雷达原点。保留原点诊断，TF 暂缺时仍可发布端点占据图。
    try {
        const auto lidar_tf = tf_buffer_->lookupTransform(
            odom_frame_, lidar_frame_, cloud.header.stamp);
        const auto & t = lidar_tf.transform.translation;
        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "lidar_origin=(%.3f, %.3f, %.3f)", t.x, t.y, t.z);
    } catch (const tf2::TransformException & error) {
        RCLCPP_DEBUG_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "No lidar TF at cloud stamp: %s", error.what());
    }
}

void TSDFMappingNode::onOdom(const OdomMsg::ConstSharedPtr msg) {

    if (!msg) return;

    if (msg->header.frame_id != odom_frame_) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring odometry in frame '%s'; expected '%s'",
            msg->header.frame_id.c_str(),
            odom_frame_.c_str());
        return;
    }
    if (!msg->child_frame_id.empty() && msg->child_frame_id != base_frame_) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring odometry child frame '%s'; expected '%s'",
            msg->child_frame_id.c_str(),
            base_frame_.c_str());
        return;
    }

    const auto & position = msg->pose.pose.position;
    const auto & orientation = msg->pose.pose.orientation;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(position.z) || !std::isfinite(orientation.x) ||
        !std::isfinite(orientation.y) || !std::isfinite(orientation.z) ||
        !std::isfinite(orientation.w)) {

        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring odometry with non-finite pose");
        return;
    }

    const auto stamp_ns = stampToNanoseconds(msg->header.stamp);
    if (stamp_ns < 0) return;

    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "odom stamp=%.3f base=(%.3f, %.3f, %.3f)",
        static_cast<double>(stamp_ns) * 1e-9,
        position.x, position.y, position.z);
}

}  // namespace small_point_lio_map_tools
