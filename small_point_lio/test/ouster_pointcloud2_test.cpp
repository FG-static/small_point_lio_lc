/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#include "lidar_adapter/ouster_pointcloud2.h"

#include <gtest/gtest.h>
#include <limits>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace small_point_lio {
namespace {

TEST(OusterPointCloud2AdapterTest, ConvertsPointOffsetsToAbsoluteTime) {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.stamp.sec = 100;
    msg.header.stamp.nanosec = 250000000;

    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2Fields(
            4,
            "x", 1, sensor_msgs::msg::PointField::FLOAT32,
            "y", 1, sensor_msgs::msg::PointField::FLOAT32,
            "z", 1, sensor_msgs::msg::PointField::FLOAT32,
            "t", 1, sensor_msgs::msg::PointField::UINT32);
    modifier.resize(2);

    sensor_msgs::PointCloud2Iterator<float> x(msg, "x");
    sensor_msgs::PointCloud2Iterator<float> y(msg, "y");
    sensor_msgs::PointCloud2Iterator<float> z(msg, "z");
    sensor_msgs::PointCloud2Iterator<uint32_t> t(msg, "t");
    *x = 1.0F;
    *y = 2.0F;
    *z = 3.0F;
    *t = 10000000U;
    ++x;
    ++y;
    ++z;
    ++t;
    *x = 4.0F;
    *y = 5.0F;
    *z = 6.0F;
    *t = 90000000U;

    const auto points = OusterPointCloud2Adapter::convert(msg);

    ASSERT_EQ(points.size(), 2U);
    EXPECT_FLOAT_EQ(points[0].position.x(), 1.0F);
    EXPECT_FLOAT_EQ(points[1].position.z(), 6.0F);
    EXPECT_NEAR(points[0].timestamp, 100.26, 1e-9);
    EXPECT_NEAR(points[1].timestamp, 100.34, 1e-9);
}

TEST(OusterPointCloud2AdapterTest, DropsNonFiniteCoordinates) {
    sensor_msgs::msg::PointCloud2 msg;
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2Fields(
            4,
            "x", 1, sensor_msgs::msg::PointField::FLOAT32,
            "y", 1, sensor_msgs::msg::PointField::FLOAT32,
            "z", 1, sensor_msgs::msg::PointField::FLOAT32,
            "t", 1, sensor_msgs::msg::PointField::UINT32);
    modifier.resize(1);

    sensor_msgs::PointCloud2Iterator<float> x(msg, "x");
    sensor_msgs::PointCloud2Iterator<float> y(msg, "y");
    sensor_msgs::PointCloud2Iterator<float> z(msg, "z");
    sensor_msgs::PointCloud2Iterator<uint32_t> t(msg, "t");
    *x = std::numeric_limits<float>::quiet_NaN();
    *y = 0.0F;
    *z = 0.0F;
    *t = 0U;

    EXPECT_TRUE(OusterPointCloud2Adapter::convert(msg).empty());
}

}  // namespace
}  // namespace small_point_lio
