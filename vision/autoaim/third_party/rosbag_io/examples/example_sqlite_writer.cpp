/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/message/ros2_messages.hpp"
#include "rosbag_io/serialization/ros2_messages_serialization.hpp"
#include "rosbag_io/storage/sqlite_storage.hpp"
#include <cmath>
#include <iostream>
#include <random>

/**
 * @brief Example program demonstrating how to write SQLite databases
 *
 * This example shows:
 * 1. Creating a SQLite database
 * 2. Creating topics for different message types
 * 3. Serializing C++ structures to CDR format
 * 4. Writing messages with proper timestamps
 */
int main(int argc, char **argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <output_db_file>" << std::endl;
        std::cerr << std::endl;
        std::cerr << "Example:" << std::endl;
        std::cerr << "  " << argv[0] << " data.db" << std::endl;
        return -1;
    }

    std::string db_path = argv[1];
    using namespace rosbag_io::storage;

    std::cout << "Creating database: " << db_path << std::endl;

    SqliteStorage storage;
    if (!storage.create(db_path)) {
        std::cerr << "Failed to create database: " << db_path << std::endl;
        return -1;
    }

    // Random number generator
    std::random_device rd;
    std::mt19937 gen(rd());
    std::normal_distribution<double> dist(0.0, 1.0);

    uint64_t start_time = 1234567890000000000ULL;

    std::cout << "\nCreating topics and writing messages..." << std::endl;

    // Create topic for IMU messages
    int64_t imu_topic_id = storage.create_topic(
            "/imu/data",
            "sensor_msgs/msg/Imu",
            "cdr",
            get_type_description_hash<rosbag_io::sensor_msgs::Imu>());

    if (imu_topic_id < 0) {
        std::cerr << "Failed to create IMU topic" << std::endl;
        return -1;
    }
    std::cout << "Created topic /imu/data [sensor_msgs/msg/Imu]" << std::endl;

    // Write IMU messages
    for (int i = 0; i < 50; ++i) {
        rosbag_io::sensor_msgs::Imu imu;
        imu.header.stamp.sec = 1234567890 + i;
        imu.header.stamp.nanosec = i * 20000000;
        imu.header.frame_id = "imu_link";

        // Random normalized quaternion
        double x = dist(gen), y = dist(gen), z = dist(gen), w = dist(gen);
        double norm = std::sqrt(x * x + y * y + z * z + w * w);
        imu.orientation.x = x / norm;
        imu.orientation.y = y / norm;
        imu.orientation.z = z / norm;
        imu.orientation.w = w / norm;

        imu.angular_velocity.x = dist(gen) * 0.1;
        imu.angular_velocity.y = dist(gen) * 0.1;
        imu.angular_velocity.z = dist(gen) * 0.1;

        imu.linear_acceleration.x = dist(gen) * 0.1;
        imu.linear_acceleration.y = dist(gen) * 0.1;
        imu.linear_acceleration.z = 9.81 + dist(gen) * 0.1;

        // Serialize to CDR format
        std::vector<std::byte> buffer = rosbag_io::serialization::serialize_cdr(imu);

        int64_t msg_id = storage.write_message(
                imu_topic_id,
                start_time + static_cast<uint64_t>(i) * 20000000ULL,
                buffer);

        if (msg_id < 0) {
            std::cerr << "Failed to write IMU message " << i << std::endl;
        }
    }
    std::cout << "  Wrote 50 IMU messages" << std::endl;

    // Create topic for Odometry messages
    int64_t odom_topic_id = storage.create_topic(
            "/odom",
            "nav_msgs/msg/Odometry",
            "cdr",
            get_type_description_hash<rosbag_io::nav_msgs::Odometry>());

    if (odom_topic_id < 0) {
        std::cerr << "Failed to create Odometry topic" << std::endl;
        return -1;
    }
    std::cout << "Created topic /odom [nav_msgs/msg/Odometry]" << std::endl;

    // Write Odometry messages
    for (int i = 0; i < 50; ++i) {
        rosbag_io::nav_msgs::Odometry odom;
        odom.header.stamp.sec = 1234567890 + i;
        odom.header.stamp.nanosec = i * 20000000;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";

        odom.pose.pose.position.x = i * 0.1;
        odom.pose.pose.position.y = dist(gen) * 0.01;
        odom.pose.pose.position.z = 0.0;

        odom.pose.pose.orientation.x = 0.0;
        odom.pose.pose.orientation.y = 0.0;
        odom.pose.pose.orientation.z = 0.0;
        odom.pose.pose.orientation.w = 1.0;

        odom.twist.twist.linear.x = 0.5;

        // Serialize to CDR format
        std::vector<std::byte> buffer = rosbag_io::serialization::serialize_cdr(odom);

        int64_t msg_id = storage.write_message(
                odom_topic_id,
                start_time + static_cast<uint64_t>(i) * 20000000ULL,
                buffer);

        if (msg_id < 0) {
            std::cerr << "Failed to write Odometry message " << i << std::endl;
        }
    }
    std::cout << "  Wrote 50 Odometry messages" << std::endl;

    // Create topic for String messages
    int64_t string_topic_id = storage.create_topic(
            "/info",
            "std_msgs/msg/String",
            "cdr",
            get_type_description_hash<rosbag_io::std_msgs::String>());

    if (string_topic_id < 0) {
        std::cerr << "Failed to create String topic" << std::endl;
        return -1;
    }
    std::cout << "Created topic /info [std_msgs/msg/String]" << std::endl;

    // Write String messages
    for (int i = 0; i < 10; ++i) {
        rosbag_io::std_msgs::String str_msg;
        str_msg.data = "SQLite message number " + std::to_string(i + 1);

        // Serialize to CDR format
        std::vector<std::byte> buffer = rosbag_io::serialization::serialize_cdr(str_msg);

        int64_t msg_id = storage.write_message(
                string_topic_id,
                start_time + static_cast<uint64_t>(i * 5) * 1000000000ULL,
                buffer);

        if (msg_id < 0) {
            std::cerr << "Failed to write String message " << i << std::endl;
        }
    }
    std::cout << "  Wrote 10 String messages" << std::endl;

    // Get statistics
    int64_t total_messages = storage.get_message_count();
    auto topics = storage.get_all_topics();

    std::cout << "\nDatabase created successfully!" << std::endl;
    std::cout << "  File: " << db_path << std::endl;
    std::cout << "  Topics: " << topics.size() << std::endl;
    std::cout << "  Total messages: " << total_messages << std::endl;

    return 0;
}
