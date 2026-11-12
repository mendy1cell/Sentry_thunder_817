/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/message/ros2_messages.hpp"
#include "rosbag_io/serialization/ros2_messages_serialization.hpp"
#include "rosbag_io/storage/sqlite_storage.hpp"
#include <iostream>
#include <unordered_map>

/**
 * @brief Example program demonstrating how to read SQLite databases
 *
 * This example shows:
 * 1. Opening a SQLite database
 * 2. Listing all topics and their message types
 * 3. Reading messages in timestamp order
 * 4. Deserializing messages to C++ structures
 */
int main(int argc, char **argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <sqlite_db_file>" << std::endl;
        std::cerr << std::endl;
        std::cerr << "Example:" << std::endl;
        std::cerr << "  " << argv[0] << " data.db" << std::endl;
        return -1;
    }

    std::string db_path = argv[1];
    using namespace rosbag_io::storage;

    std::cout << "Opening database: " << db_path << std::endl;

    SqliteStorage storage;
    if (!storage.open(db_path, SqliteStorage::OpenMode::ReadOnly)) {
        std::cerr << "Failed to open database: " << db_path << std::endl;
        return -1;
    }

    // Get all topics
    auto topics = storage.get_all_topics();
    std::cout << "\nFound " << topics.size() << " topics:" << std::endl;
    for (const auto &topic: topics) {
        std::cout << "  [" << topic.id << "] " << topic.name << " [" << topic.type << "]" << std::endl;
    }

    // Get message count
    int64_t message_count = storage.get_message_count();
    std::cout << "\nTotal messages: " << message_count << std::endl;

    // Build topic_id -> topic_info mapping for efficient lookup
    struct TopicInfo {
        int64_t id;
        std::string name;
        std::string type;
        std::string serialization_format;
    };
    std::unordered_map<int64_t, TopicInfo> topic_map;
    for (const auto &topic: topics) {
        topic_map[topic.id] = {.id = topic.id, .name = topic.name, .type = topic.type, .serialization_format = topic.serialization_format};
    }

    // Stream read all messages in timestamp order
    std::cout << "\nReading messages..." << std::endl;

    int display_count = 0;
    constexpr int max_display = 5;

    storage.read_all_messages([&topic_map, &display_count](const rosbag_io::storage::MessageData &msg) {
        if (display_count >= max_display) {
            return;// Already displayed enough messages
        }

        auto it = topic_map.find(msg.topic_id);
        TopicInfo info = (it != topic_map.end()) ? it->second : TopicInfo{.id = msg.topic_id, .name = "unknown", .type = "unknown", .serialization_format = ""};

        std::cout << "\nMessage " << (display_count + 1) << ":" << std::endl;
        std::cout << "  Topic: " << info.name << std::endl;
        std::cout << "  Type: " << info.type << std::endl;
        std::cout << "  Timestamp: " << msg.timestamp << " ns" << std::endl;
        std::cout << "  Data size: " << msg.data.size() << " bytes" << std::endl;

        // Try to deserialize based on message type and serialization format
        if (info.serialization_format == "cdr") {
            if (info.type == "sensor_msgs/msg/Imu") {
                rosbag_io::sensor_msgs::Imu imu;
                if (rosbag_io::serialization::deserialize_cdr(
                            reinterpret_cast<const std::byte *>(msg.data.data()), msg.data.size(), imu)) {
                    std::cout << "  Frame ID: " << imu.header.frame_id << std::endl;
                    std::cout << "  Orientation: (" << imu.orientation.x << ", " << imu.orientation.y << ", "
                              << imu.orientation.z << ", " << imu.orientation.w << ")" << std::endl;
                    std::cout << "  Angular velocity: (" << imu.angular_velocity.x << ", " << imu.angular_velocity.y << ", "
                              << imu.angular_velocity.z << ")" << std::endl;
                    std::cout << "  Linear acceleration: (" << imu.linear_acceleration.x << ", " << imu.linear_acceleration.y << ", "
                              << imu.linear_acceleration.z << ")" << std::endl;
                }
            } else if (info.type == "nav_msgs/msg/Odometry") {
                rosbag_io::nav_msgs::Odometry odom;
                if (rosbag_io::serialization::deserialize_cdr(
                            reinterpret_cast<const std::byte *>(msg.data.data()), msg.data.size(), odom)) {
                    std::cout << "  Frame: " << odom.header.frame_id << " -> " << odom.child_frame_id << std::endl;
                    std::cout << "  Position: (" << odom.pose.pose.position.x << ", " << odom.pose.pose.position.y << ", "
                              << odom.pose.pose.position.z << ")" << std::endl;
                    std::cout << "  Orientation: (" << odom.pose.pose.orientation.x << ", " << odom.pose.pose.orientation.y << ", "
                              << odom.pose.pose.orientation.z << ", " << odom.pose.pose.orientation.w << ")" << std::endl;
                    std::cout << "  Velocity: (" << odom.twist.twist.linear.x << ", " << odom.twist.twist.linear.y << ", "
                              << odom.twist.twist.linear.z << ")" << std::endl;
                }
            } else if (info.type == "std_msgs/msg/String") {
                rosbag_io::std_msgs::String str;
                if (rosbag_io::serialization::deserialize_cdr(
                            reinterpret_cast<const std::byte *>(msg.data.data()), msg.data.size(), str)) {
                    std::cout << "  Content: " << str.data << std::endl;
                }
            } else if (info.type == "geometry_msgs/msg/TransformStamped") {
                rosbag_io::geometry_msgs::TransformStamped tf;
                if (rosbag_io::serialization::deserialize_cdr(
                            reinterpret_cast<const std::byte *>(msg.data.data()), msg.data.size(), tf)) {
                    std::cout << "  Frame: " << tf.header.frame_id << " -> " << tf.child_frame_id << std::endl;
                    std::cout << "  Translation: (" << tf.transform.translation.x << ", "
                              << tf.transform.translation.y << ", " << tf.transform.translation.z << ")" << std::endl;
                    std::cout << "  Rotation: (" << tf.transform.rotation.x << ", " << tf.transform.rotation.y << ", "
                              << tf.transform.rotation.z << ", " << tf.transform.rotation.w << ")" << std::endl;
                }
            }
        }

        display_count++;
    });

    if (message_count > max_display) {
        std::cout << "\n... and " << (message_count - max_display) << " more messages" << std::endl;
    }

    std::cout << "\nFinished reading database." << std::endl;

    return 0;
}
