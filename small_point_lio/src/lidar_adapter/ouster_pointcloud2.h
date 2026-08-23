/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm implementation.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#pragma once

#include "base_lidar.h"
#include <bit>
#include <cstdint>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace small_point_lio {

    class OusterPointCloud2Adapter : public LidarAdapterBase {
    private:
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription;

        /// 位级检查不受工程全局 -ffast-math 的有限数假设影响。
        static bool is_finite(float value) {
            constexpr uint32_t exponent_mask = 0x7f800000U;
            return (std::bit_cast<uint32_t>(value) & exponent_mask)
                    != exponent_mask;
        }

    public:
        /// 将 Ouster 的帧起始时间和逐点纳秒偏移合成为绝对时间。
        static std::vector<common::Point> convert(
                const sensor_msgs::msg::PointCloud2 &msg) {
            sensor_msgs::PointCloud2ConstIterator<float> point_x(msg, "x");
            sensor_msgs::PointCloud2ConstIterator<float> point_y(msg, "y");
            sensor_msgs::PointCloud2ConstIterator<float> point_z(msg, "z");
            sensor_msgs::PointCloud2ConstIterator<uint32_t> point_time(msg, "t");

            const double scan_time = static_cast<double>(msg.header.stamp.sec)
                    + static_cast<double>(msg.header.stamp.nanosec) * 1e-9;
            const size_t size = static_cast<size_t>(msg.width) * msg.height;
            std::vector<common::Point> pointcloud;
            pointcloud.reserve(size);

            for (size_t i = 0; i < size; ++i) {
                if (is_finite(*point_x)
                        && is_finite(*point_y)
                        && is_finite(*point_z)) {
                    common::Point point;
                    point.position << *point_x, *point_y, *point_z;
                    point.timestamp = scan_time
                            + static_cast<double>(*point_time) * 1e-9;
                    pointcloud.push_back(point);
                }
                ++point_x;
                ++point_y;
                ++point_z;
                ++point_time;
            }
            return pointcloud;
        }

        inline void setup_subscription(
                rclcpp::Node *node,
                const std::string &topic,
                std::function<void(const std::vector<common::Point> &)> callback) override {
            subscription = node->create_subscription<sensor_msgs::msg::PointCloud2>(
                    topic,
                    rclcpp::SensorDataQoS(),
                    [callback](const sensor_msgs::msg::PointCloud2 &msg) {
                        callback(convert(msg));
                    });
        }
    };

}// namespace small_point_lio
