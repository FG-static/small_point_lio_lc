#include "small_point_lio_map_tools/tsdf_mapping_node.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <initializer_list>
#include <limits>
#include <set>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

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

}  // namespace
}  // namespace small_point_lio_map_tools
