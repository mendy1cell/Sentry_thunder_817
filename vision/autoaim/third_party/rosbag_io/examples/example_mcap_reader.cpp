/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/message/ros2_messages.hpp"
#include "rosbag_io/serialization/ros2_messages_serialization.hpp"
#include <iomanip>
#include <iostream>
#include <mcap/reader.hpp>

/**
 * @brief Example program demonstrating how to read MCAP files
 *
 * This example shows:
 * 1. Opening an MCAP file
 * 2. Listing all topics and their message schemas
 * 3. Reading and deserializing messages
 * 4. Displaying message content in a human-readable format
 */
int main(int argc, char **argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <mcap_file>" << std::endl;
        std::cerr << std::endl;
        std::cerr << "Example:" << std::endl;
        std::cerr << "  " << argv[0] << " data.mcap" << std::endl;
        return -1;
    }

    std::string file_path = argv[1];

    // Open MCAP file
    mcap::McapReader reader;
    mcap::Status status = reader.open(file_path);
    if (!status.ok()) {
        std::cerr << "Failed to open MCAP file: " << status.message << std::endl;
        return -1;
    }

    std::cout << "Reading MCAP file: " << file_path << std::endl;

    // Print topic summary
    std::cout << "\nTopic Summary:" << std::endl;
    for (const auto &[id, channel]: reader.channels()) {
        std::cout << "  [" << channel->topic << "] " << reader.schema(channel->schemaId)->name << std::endl;
    }

    // Read all messages
    auto onProblem = [](const mcap::Status &problem) {
        std::cerr << "Warning: " << problem.message << std::endl;
    };

    std::cout << "Reading messages..." << std::endl;
    auto messages = reader.readMessages(onProblem);

    int message_count = 0;
    int display_count = 0;
    const int max_display = 5;

    for (const auto &messageView: messages) {
        const mcap::Channel &channel = *messageView.channel;
        const mcap::Schema &schema = *messageView.schema;
        message_count++;

        // Display first few messages
        if (display_count < max_display) {
            std::cout << "\nMessage " << (display_count + 1) << ":" << std::endl;
            std::cout << "  Topic: " << channel.topic << std::endl;
            std::cout << "  Type: " << schema.name << std::endl;
            std::cout << "  Encoding: " << channel.messageEncoding << std::endl;
            std::cout << "  Log time: " << messageView.message.logTime << " ns" << std::endl;
            std::cout << "  Publish time: " << messageView.message.publishTime << " ns" << std::endl;
            std::cout << "  Data size: " << messageView.message.dataSize << " bytes" << std::endl;

            // Try to deserialize based on message type
            if (channel.messageEncoding == "cdr") {
                if (schema.name == "sensor_msgs/msg/Imu") {
                    rosbag_io::sensor_msgs::Imu msg;
                    if (rosbag_io::serialization::deserialize_cdr(messageView.message.data, messageView.message.dataSize, msg)) {
                        std::cout << "  Frame ID: " << msg.header.frame_id << std::endl;
                        std::cout << "  Orientation: (" << msg.orientation.x << ", " << msg.orientation.y << ", "
                                  << msg.orientation.z << ", " << msg.orientation.w << ")" << std::endl;
                        std::cout << "  Angular velocity: (" << msg.angular_velocity.x << ", " << msg.angular_velocity.y << ", "
                                  << msg.angular_velocity.z << ")" << std::endl;
                    }
                } else if (schema.name == "nav_msgs/msg/Odometry") {
                    rosbag_io::nav_msgs::Odometry msg;
                    if (rosbag_io::serialization::deserialize_cdr(messageView.message.data, messageView.message.dataSize, msg)) {
                        std::cout << "  Frame: " << msg.header.frame_id << " -> " << msg.child_frame_id << std::endl;
                        std::cout << "  Position: (" << msg.pose.pose.position.x << ", " << msg.pose.pose.position.y << ", "
                                  << msg.pose.pose.position.z << ")" << std::endl;
                        std::cout << "  Velocity: (" << msg.twist.twist.linear.x << ", " << msg.twist.twist.linear.y << ", "
                                  << msg.twist.twist.linear.z << ")" << std::endl;
                    }
                } else if (schema.name == "std_msgs/msg/String") {
                    rosbag_io::std_msgs::String msg;
                    if (rosbag_io::serialization::deserialize_cdr(messageView.message.data, messageView.message.dataSize, msg)) {
                        std::cout << "  Content: " << msg.data << std::endl;
                    }
                } else if (schema.name == "geometry_msgs/msg/TransformStamped") {
                    rosbag_io::geometry_msgs::TransformStamped msg;
                    if (rosbag_io::serialization::deserialize_cdr(messageView.message.data, messageView.message.dataSize, msg)) {
                        std::cout << "  Frame: " << msg.header.frame_id << " -> " << msg.child_frame_id << std::endl;
                        std::cout << "  Translation: (" << msg.transform.translation.x << ", "
                                  << msg.transform.translation.y << ", " << msg.transform.translation.z << ")" << std::endl;
                    }
                }
            }
            display_count++;
        }
    }

    reader.close();

    std::cout << "\nTotal messages: " << message_count << std::endl;

    return 0;
}
