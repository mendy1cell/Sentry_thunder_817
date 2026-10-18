/**
 * This file is part of Small Point-LIO, an advanced Point-LIO algorithm
 * implementation. Copyright (C) 2025  Yingjie Huang Licensed under the MIT
 * License. See License.txt in the project root for license information.
 */

#pragma once

#include "base_lidar.h"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace rose_nav::lm {

/**
 * Minimal generic PointCloud2 adapter for producers that publish plain xyz
 * clouds (optionally plus a time field). It is the counterpart to the real-car
 * LivoxPointCloud2Adapter and is used by the sim backend, whose gz plugin
 * publishes xyz (and rgb) with no per-point time/tag.
 *
 * - x/y/z are mandatory and read unconditionally.
 * - A float `time` field, when present, is a microsecond offset relative to
 *   header.stamp (Velodyne convention).
 * - A double `timestamp` field, when present, is absolute nanoseconds (Livox
 *   RTLT convention).
 * - Absent both time fields, every point inherits header.stamp.
 * - An optional uint8 `tag` field filters out points whose Livox return-type
 *   bits are set (identical filter to LivoxPointCloud2Adapter).
 */
class PointCloud2XyzAdapter: public LidarAdapterBase {
private:
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription;

public:
    inline void setup_subscription(
        rclcpp::Node* node,
        const std::string& topic,
        std::function<void(std::vector<common::Point>&, const rclcpp::Time&)> callback
    ) override {
        subscription = node->create_subscription<sensor_msgs::msg::PointCloud2>(
            topic,
            rclcpp::SensorDataQoS(),
            [callback](const sensor_msgs::msg::PointCloud2& msg) {
                auto has_field = [&msg](const std::string& name) {
                    for (const auto& field : msg.fields) {
                        if (field.name == name) {
                            return true;
                        }
                    }
                    return false;
                };

                const double base_time =
                    msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;

                sensor_msgs::PointCloud2ConstIterator<float> out_x(msg, "x");
                sensor_msgs::PointCloud2ConstIterator<float> out_y(msg, "y");
                sensor_msgs::PointCloud2ConstIterator<float> out_z(msg, "z");
                const size_t size = msg.width * msg.height;

                std::vector<common::Point> pointcloud;
                pointcloud.reserve(size);

                const bool has_tag = has_field("tag");

                // Timestamp = offset + field_value * scale. The iterator is
                // advanced together with x/y/z in the loop increment clause so
                // the tag filter `continue` can never desynchronize them.
                auto emit = [&](auto& out_time, double offset, double scale,
                                bool with_tag) {
                    if (with_tag) {
                        sensor_msgs::PointCloud2ConstIterator<uint8_t> out_tag(msg, "tag");
                        for (size_t i = 0; i < size;
                             ++i, ++out_x, ++out_y, ++out_z, ++out_time, ++out_tag) {
                            if ((*out_tag & 0b00110000) || (*out_tag & 0b00001100)
                                || (*out_tag & 0b00000011)) [[unlikely]] {
                                continue;
                            }
                            common::Point point;
                            point.position << *out_x, *out_y, *out_z;
                            point.timestamp =
                                offset + static_cast<double>(*out_time) * scale;
                            pointcloud.push_back(point);
                        }
                    } else {
                        for (size_t i = 0; i < size;
                             ++i, ++out_x, ++out_y, ++out_z, ++out_time) {
                            common::Point point;
                            point.position << *out_x, *out_y, *out_z;
                            point.timestamp =
                                offset + static_cast<double>(*out_time) * scale;
                            pointcloud.push_back(point);
                        }
                    }
                };

                if (has_field("time")) {
                    sensor_msgs::PointCloud2ConstIterator<float> out_time(msg, "time");
                    emit(out_time, base_time, 1e-6, has_tag);
                } else if (has_field("timestamp")) {
                    sensor_msgs::PointCloud2ConstIterator<double> out_time(msg, "timestamp");
                    emit(out_time, 0.0, 1e-9, has_tag);
                } else if (has_tag) {
                    // header.stamp fallback, still honoring the tag filter.
                    sensor_msgs::PointCloud2ConstIterator<uint8_t> out_tag(msg, "tag");
                    for (size_t i = 0; i < size;
                         ++i, ++out_x, ++out_y, ++out_z, ++out_tag) {
                        if ((*out_tag & 0b00110000) || (*out_tag & 0b00001100)
                            || (*out_tag & 0b00000011)) [[unlikely]] {
                            continue;
                        }
                        common::Point point;
                        point.position << *out_x, *out_y, *out_z;
                        point.timestamp = base_time;
                        pointcloud.push_back(point);
                    }
                } else {
                    for (size_t i = 0; i < size; ++i, ++out_x, ++out_y, ++out_z) {
                        common::Point point;
                        point.position << *out_x, *out_y, *out_z;
                        point.timestamp = base_time;
                        pointcloud.push_back(point);
                    }
                }

                callback(pointcloud, msg.header.stamp);
            }
        );
    }
};

} // namespace rose_nav::lm
