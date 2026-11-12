/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/message/ros1_messages.hpp"
#include "rosbag_io/serialization/ros1_messages_serialization.hpp"
#include "rosbag_io/storage/ros1_bag_reader.hpp"
#include <iomanip>
#include <iostream>

/**
 * @brief Example program demonstrating how to read ROS1 bag files
 *
 * This example shows:
 * 1. Opening a ROS1 bag file
 * 2. Listing all topics and their message types
 * 3. Reading messages from specific topics
 * 4. Deserializing messages to C++ structures
 */
int main(int argc, char **argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <ros1_bag_file> [topic_name]" << std::endl;
        std::cerr << std::endl;
        std::cerr << "Examples:" << std::endl;
        std::cerr << "  " << argv[0] << " data.bag                      # List all topics" << std::endl;
        std::cerr << "  " << argv[0] << " data.bag /imu/data             # Read IMU messages" << std::endl;
        std::cerr << "  " << argv[0] << " data.bag /camera/image_raw     # Read camera messages" << std::endl;
        std::cerr << "  " << argv[0] << " data.bag /tf                    # Read TF transforms" << std::endl;
        return -1;
    }

    std::string bag_file = argv[1];

    try {
        // Open the bag file
        std::cout << "Opening bag file: " << bag_file << std::endl;
        rosbag_io::rosbag::BagReader reader(bag_file);

        // Display bag header information
        const auto &header = reader.header();
        std::cout << "Bag version: " << header.version << std::endl;
        std::cout << "Connections: " << header.conn_count << std::endl;
        std::cout << "Chunks: " << header.chunk_count << std::endl;
        std::cout << std::endl;

        // Get all topics
        auto topics = reader.get_topics();
        std::cout << "Available topics (" << topics.size() << "):" << std::endl;
        for (const auto &topic: topics) {
            std::string msg_type = reader.get_message_type(topic);
            std::cout << "  " << topic << " [" << msg_type << "]" << std::endl;
        }
        std::cout << std::endl;

        // If no specific topic is requested, exit after listing topics
        if (argc < 3) {
            std::cout << "Specify a topic name to read its messages." << std::endl;
            return 0;
        }

        // Read messages from the specified topic
        std::string target_topic = argv[2];
        std::cout << "Reading messages from topic: " << target_topic << std::endl;

        auto messages = reader.read_all_messages(target_topic);
        std::cout << "Found " << messages.size() << " messages" << std::endl;

        if (messages.empty()) {
            return 0;
        }

        // Display first few messages
        size_t max_display = std::min(static_cast<size_t>(5), messages.size());
        std::cout << "\nFirst " << max_display << " messages:" << std::endl;

        for (size_t i = 0; i < max_display; ++i) {
            const auto &msg = messages[i];
            std::cout << "\nMessage " << (i + 1) << ":" << std::endl;
            std::cout << "  Timestamp: " << msg.sec << "." << std::setfill('0') << std::setw(9) << msg.nsec << std::endl;
            std::cout << "  Data size: " << msg.data.size() << " bytes" << std::endl;
            std::cout << "  Type: " << msg.msg_type << std::endl;

            // Try to deserialize based on message type
            if (msg.msg_type == "sensor_msgs/Imu") {
                rosbag_io::sensor_msgs::Imu imu;
                if (rosbag_io::ros::serialization::deserialize(msg.data, imu)) {
                    std::cout << "  Orientation: (" << imu.orientation.x << ", " << imu.orientation.y << ", "
                              << imu.orientation.z << ", " << imu.orientation.w << ")" << std::endl;
                    std::cout << "  Angular velocity: (" << imu.angular_velocity.x << ", " << imu.angular_velocity.y << ", "
                              << imu.angular_velocity.z << ")" << std::endl;
                    std::cout << "  Linear acceleration: (" << imu.linear_acceleration.x << ", " << imu.linear_acceleration.y << ", "
                              << imu.linear_acceleration.z << ")" << std::endl;
                }
            } else if (msg.msg_type == "nav_msgs/Odometry") {
                rosbag_io::nav_msgs::Odometry odom;
                if (rosbag_io::ros::serialization::deserialize(msg.data, odom)) {
                    std::cout << "  Position: (" << odom.pose.pose.position.x << ", " << odom.pose.pose.position.y << ", "
                              << odom.pose.pose.position.z << ")" << std::endl;
                    std::cout << "  Frame: " << odom.header.frame_id << " -> " << odom.child_frame_id << std::endl;
                }
            } else if (msg.msg_type == "std_msgs/String") {
                rosbag_io::std_msgs::String str;
                if (rosbag_io::ros::serialization::deserialize(msg.data, str)) {
                    std::cout << "  Content: " << str.data << std::endl;
                }
            }
        }

        // Display time range
        if (!messages.empty()) {
            std::cout << "\nTime range:" << std::endl;
            std::cout << "  Start: " << messages.front().sec << "." << std::setfill('0') << std::setw(9)
                      << messages.front().nsec << std::endl;
            std::cout << "  End: " << messages.back().sec << "." << std::setfill('0') << std::setw(9)
                      << messages.back().nsec << std::endl;
            std::cout << "  Duration: " << (messages.back().sec - messages.front().sec) << " seconds" << std::endl;
        }

        return 0;
    } catch (const std::exception &e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return -1;
    }
}
