#include "small_point_lio_map_tools/tsdf_mapping_node.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <set>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

namespace small_point_lio_map_tools {
namespace {

using namespace std::chrono_literals;
using Cloud = sensor_msgs::msg::PointCloud2;
using Point = std::array<float, 3>;

Cloud makeCloud(int second, std::initializer_list<Point> points) {
    Cloud cloud;
    cloud.header.frame_id = "odom";
    cloud.header.stamp.sec = second;
    cloud.header.stamp.nanosec = 123456789;
    sensor_msgs::PointCloud2Modifier fields(cloud);
    fields.setPointCloud2FieldsByString(1, "xyz");
    fields.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> xyz(cloud, "x");
    for (const auto & point : points) {
        xyz[0] = point[0];
        xyz[1] = point[1];
        xyz[2] = point[2];
        ++xyz;
    }
    return cloud;
}

// 哈希集合的遍历顺序不固定，比较中心坐标集合和点数，分别检查位置和去重。
std::set<Point> centers(const Cloud & cloud) {
    std::set<Point> result;
    sensor_msgs::PointCloud2ConstIterator<float> xyz(cloud, "x");
    for (; xyz != xyz.end(); ++xyz)
        result.insert({xyz[0], xyz[1], xyz[2]});
    return result;
}

class TSDFMappingTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(TSDFMappingTest, AccumulatesHitsAndRetainsSnapshotWithoutTF) {
    const std::string input = "/tsdf_test/input";
    const std::string output = "/tsdf_test/output";
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("cloud_topic", input),
        rclcpp::Parameter("occupied_voxels_topic", output),
        rclcpp::Parameter("resolution", 0.5)});
    auto mapper = std::make_shared<TSDFMappingNode>(options);
    auto probe = std::make_shared<rclcpp::Node>("tsdf_test_probe");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(mapper);
    executor.add_node(probe);
    const auto waitUntil = [&](const auto & ready) {
        const auto deadline = std::chrono::steady_clock::now() + 4s;
        while (!ready() && std::chrono::steady_clock::now() < deadline)
            executor.spin_once(20ms);
        return ready();
    };

    auto publisher = probe->create_publisher<Cloud>(input, rclcpp::SensorDataQoS());
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    Cloud::ConstSharedPtr map;
    Cloud::ConstSharedPtr empty_surface;
    auto surface_reader = probe->create_subscription<Cloud>(
        "/tsdf/surface_cloud", qos, [&](Cloud::ConstSharedPtr msg) { empty_surface = msg; });
    auto reader = probe->create_subscription<Cloud>(
        output, qos, [&](Cloud::ConstSharedPtr msg) { map = msg; });
    ASSERT_TRUE(waitUntil([&] { return publisher->get_subscription_count() > 0; }));

    auto invalid = makeCloud(1, {{20.0F, 0.0F, 0.0F}});
    invalid.header.frame_id = "map";
    publisher->publish(invalid);
    invalid.header.frame_id = "odom";
    invalid.data.pop_back();
    publisher->publish(invalid);

    auto first = makeCloud(2, {
        {0.0F, 0.0F, 0.0F}, {0.49F, 0.01F, 0.1F},
        {-0.01F, 0.0F, 0.0F}, {-0.5F, 0.0F, 0.0F},
        {0.5F, -0.51F, 1.0F},
        {std::numeric_limits<float>::quiet_NaN(), 1.0F, 0.0F},
        {1.0F, std::numeric_limits<float>::infinity(), 0.0F},
        {1.0F, 1.0F, std::numeric_limits<float>::max()}});
    publisher->publish(first);
    ASSERT_TRUE(waitUntil([&] { return map && map->header.stamp.sec == 2; }));
    EXPECT_EQ(map->header, first.header);
    EXPECT_TRUE(map->is_dense);
    EXPECT_EQ(map->height, 1u);
    ASSERT_EQ(map->width, 3u);
    std::set<Point> expected = {
        {0.25F, 0.25F, 0.25F}, {-0.25F, 0.25F, 0.25F}, {0.75F, -0.75F, 1.25F}};
    EXPECT_EQ(centers(*map), expected);

    // 没有雷达 TF 时端点仍然占据，但无法计算 TSDF。表面快照应为空且格式有效。
    ASSERT_TRUE(waitUntil([&] { return empty_surface && empty_surface->header == first.header; }));
    EXPECT_EQ(empty_surface->width, 0u);
    EXPECT_EQ(empty_surface->height, 1u);
    EXPECT_TRUE(empty_surface->data.empty());
    EXPECT_EQ(empty_surface->fields.size(), 3u);

    const auto second = makeCloud(3, {{-0.1F, 0.1F, 0.1F}, {0.0F, 0.0F, -0.1F}});
    publisher->publish(second);
    ASSERT_TRUE(waitUntil([&] { return map->header.stamp.sec == 3; }));
    expected.insert({0.25F, 0.25F, -0.25F});
    ASSERT_EQ(map->width, expected.size());
    EXPECT_EQ(centers(*map), expected);

    // 停止输入后重新订阅，仍应拿到最后一次发布的完整地图。
    Cloud::ConstSharedPtr retained;
    auto late_reader = probe->create_subscription<Cloud>(
        output, qos, [&](Cloud::ConstSharedPtr msg) { retained = msg; });
    ASSERT_TRUE(waitUntil([&] { return retained != nullptr; }));
    EXPECT_EQ(retained->header, second.header);
    EXPECT_EQ(retained->width, expected.size());
    EXPECT_EQ(centers(*retained), expected);
}

TEST_F(TSDFMappingTest, PublishesInterpolatedSurfaceAcrossBlockBoundary) {
    const std::string input = "/tsdf_surface_test/input";
    const std::string surface = "/tsdf/surface_cloud";
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("cloud_topic", input),
        rclcpp::Parameter("resolution", 0.2),
        rclcpp::Parameter("truncation_distance", 0.4)});
    auto mapper = std::make_shared<TSDFMappingNode>(options);
    auto probe = std::make_shared<rclcpp::Node>("tsdf_surface_probe");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(mapper);
    executor.add_node(probe);

    tf2_ros::StaticTransformBroadcaster static_tf(probe);
    geometry_msgs::msg::TransformStamped lidar_tf;
    lidar_tf.header.stamp = probe->now();
    lidar_tf.header.frame_id = "odom";
    lidar_tf.child_frame_id = "livox_frame";
    lidar_tf.transform.rotation.w = 1.0;
    static_tf.sendTransform(lidar_tf);

    const auto waitUntil = [&](const auto & ready) {
        const auto deadline = std::chrono::steady_clock::now() + 4s;
        while (!ready() && std::chrono::steady_clock::now() < deadline)
            executor.spin_once(20ms);
        return ready();
    };

    auto publisher = probe->create_publisher<Cloud>(input, rclcpp::SensorDataQoS());
    Cloud::ConstSharedPtr map;
    auto reader = probe->create_subscription<Cloud>(
        surface, rclcpp::QoS(1).reliable().transient_local(),
        [&](Cloud::ConstSharedPtr msg) { map = msg; });
    ASSERT_TRUE(waitUntil([&] { return publisher->get_subscription_count() > 0; }));

    // 单条 +X 射线。x=1.50 和 1.70 的 TSDF 异号，交点应为 1.56，
    // y、z 保持所在列的中心 0.10。旧的近零带筛选会错误返回 x=1.50。
    const auto cloud = makeCloud(4, {{1.56F, 0.0F, 0.0F}});
    for (int i = 0; i < 3 && !(map && map->width > 0); ++i) {
        publisher->publish(cloud);
        waitUntil([&] { return map && map->width > 0; });
    }
    ASSERT_TRUE(map);
    ASSERT_EQ(map->width, 1u);
    EXPECT_EQ(map->header, cloud.header);
    EXPECT_EQ(map->height, 1u);
    EXPECT_EQ(map->row_step, map->data.size());
    EXPECT_TRUE(map->is_dense);
    const auto crossing = *centers(*map).begin();
    EXPECT_NEAR(crossing[0], 1.56, 1e-6);
    EXPECT_NEAR(crossing[1], 0.10, 1e-6);
    EXPECT_NEAR(crossing[2], 0.10, 1e-6);
}

}  // namespace
}  // namespace small_point_lio_map_tools
