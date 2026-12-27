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
        "base_frame=%s lidar_frame=%s occupied_cloud=%s resolution=%.3f m",
        cloud_topic_.c_str(),
        odom_topic_.c_str(),
        odom_frame_.c_str(),
        base_frame_.c_str(),
        lidar_frame_.c_str(),
        occupied_voxels_topic_.c_str(),
        resolution_);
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
    resolution_ = static_cast<float>(declare_parameter<double>("resolution", kDefaultResolution));

    if (!std::isfinite(resolution_) || resolution_ <= 0.0F) {

        RCLCPP_WARN(get_logger(), "Invalid resolution, using %.2f m", kDefaultResolution);
        resolution_ = kDefaultResolution;
    }
    if (occupied_voxels_topic_.empty()) occupied_voxels_topic_ = "/tsdf/occupied_cloud";
    if (free_voxels_topic_.empty()) free_voxels_topic_ = "/tsdf/free_cloud";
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
            } catch (const std::exception &) {

            }
        }

        ++valid_count;
    }

    if (valid_count == 0) return;
    pending_map_header_ = msg->header;
    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "cloud stamp=%.3f valid=%zu occupied_voxels=%zu",
        stampToNanoseconds(msg->header.stamp) * 1e-9, valid_count, occupied_voxels_.size());
}

void TSDFMappingNode::publishCloud(
    rclcpp::Publisher<CloudMsg>::SharedPtr pub,
    const std::unordered_set<VoxelKey, VoxelKeyHash> & voxels) {

    if (!pending_map_header_) return;

    CloudMsg cloud;
    cloud.header = *pending_map_header_;
    cloud.is_dense = true;
    // 调整点云大小
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz"); // 表示使用 1 组字段 xyz 描述点云（实际生成字段 x, y, z）
    // 如果是 modifier.setPointCloud2FieldsByString(2, "rgba"); 实际生成字段 x, y, z, rgba
    // 这些字段表示 cloud 数据中不同字节偏移存的内容，当前是
    //        x   y   z    padding
    // offset 0-4 0-8 0-12 0-16
    modifier.resize(voxels.size());

    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"); // 操作的点云为 cloud，访问的字段名称为 "x"
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    for (const auto & key : voxels) {

        // 每格用几何中心表示，重复观测或改变输入点的顺序都不会移动该点。
        *x = (key.x + 0.5F) * resolution_;
        *y = (key.y + 0.5F) * resolution_;
        *z = (key.z + 0.5F) * resolution_;
        // 移动迭代器到下一个点的对应字段
        ++x;
        ++y;
        ++z;
    }
    pub->publish(cloud);
    // 两个定时器共用这份 header，这里不清掉，否则先运行的那个会让另一个直接返回。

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
