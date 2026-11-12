/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/message/ros2_messages.hpp"
#include "rosbag_io/serialization/ros2_messages_serialization.hpp"
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <mcap/writer.hpp>
#include <random>

/**
 * @brief Example program demonstrating how to write MCAP files
 *
 * This example shows:
 * 1. Creating an MCAP file
 * 2. Registering message schemas
 * 3. Creating channels for topics
 * 4. Writing messages with proper CDR serialization
 */
int main(int argc, char **argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <output_mcap_file>" << std::endl;
        std::cerr << std::endl;
        std::cerr << "Example:" << std::endl;
        std::cerr << "  " << argv[0] << " output.mcap" << std::endl;
        return -1;
    }

    std::string output_file = argv[1];

    try {
        // Open output file
        std::ofstream out(output_file, std::ios::binary);
        if (!out.is_open()) {
            throw std::runtime_error("Failed to open output file: " + output_file);
        }

        // Create MCAP writer
        mcap::McapWriter writer;
        mcap::McapWriterOptions options("example_mcap_writer");
        writer.open(out, options);

        std::cout << "Creating MCAP file: " << output_file << std::endl;

        // Random number generator
        std::random_device rd;
        std::mt19937 gen(rd());
        std::normal_distribution<double> dist(0.0, 1.0);

        uint64_t start_time = 1234567890000000000ULL;// nanoseconds

        std::cout << "\nWriting sample messages..." << std::endl;

        // Register schemas
        mcap::Schema imu_schema_record;
        imu_schema_record.id = 1;
        imu_schema_record.name = "sensor_msgs/msg/Imu";
        imu_schema_record.encoding = "ros2msg";
        writer.addSchema(imu_schema_record);

        mcap::Schema odom_schema_record;
        odom_schema_record.id = 2;
        odom_schema_record.name = "nav_msgs/msg/Odometry";
        odom_schema_record.encoding = "ros2msg";
        writer.addSchema(odom_schema_record);

        mcap::Schema string_schema_record;
        string_schema_record.id = 3;
        string_schema_record.name = "std_msgs/msg/String";
        string_schema_record.encoding = "ros2msg";
        writer.addSchema(string_schema_record);

        // Create channels
        mcap::Channel imu_channel;
        imu_channel.id = 1;
        imu_channel.topic = "/imu/data";
        imu_channel.messageEncoding = "cdr";
        imu_channel.schemaId = imu_schema_record.id;
        writer.addChannel(imu_channel);

        mcap::Channel odom_channel;
        odom_channel.id = 2;
        odom_channel.topic = "/odom";
        odom_channel.messageEncoding = "cdr";
        odom_channel.schemaId = odom_schema_record.id;
        writer.addChannel(odom_channel);

        mcap::Channel string_channel;
        string_channel.id = 3;
        string_channel.topic = "/info";
        string_channel.messageEncoding = "cdr";
        string_channel.schemaId = string_schema_record.id;
        writer.addChannel(string_channel);

        std::cout << "Created channels:" << std::endl;
        std::cout << "  /imu/data [sensor_msgs/msg/Imu]" << std::endl;
        std::cout << "  /odom [nav_msgs/msg/Odometry]" << std::endl;
        std::cout << "  /info [std_msgs/msg/String]" << std::endl;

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

            // Serialize using CDR
            std::vector<std::byte> buffer = rosbag_io::serialization::serialize_cdr(imu);

            mcap::Message msg;
            msg.channelId = imu_channel.id;
            msg.sequence = i;
            msg.logTime = start_time + static_cast<uint64_t>(i) * 20000000ULL;
            msg.publishTime = msg.logTime;
            msg.data = buffer.data();
            msg.dataSize = buffer.size();

            mcap::Status status = writer.write(msg);
            if (!status.ok()) {
                throw std::runtime_error("Failed to write output file: " + output_file);
            }
        }
        std::cout << "  Wrote 50 IMU messages" << std::endl;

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
            odom.twist.twist.linear.y = 0.0;
            odom.twist.twist.linear.z = 0.0;

            // Serialize using CDR
            std::vector<std::byte> buffer = rosbag_io::serialization::serialize_cdr(odom);

            mcap::Message msg;
            msg.channelId = odom_channel.id;
            msg.sequence = i;
            msg.logTime = start_time + static_cast<uint64_t>(i) * 20000000ULL;
            msg.publishTime = msg.logTime;
            msg.data = buffer.data();
            msg.dataSize = buffer.size();

            mcap::Status status = writer.write(msg);
            if (!status.ok()) {
                throw std::runtime_error("Failed to write output file: " + output_file);
            }
        }
        std::cout << "  Wrote 50 Odometry messages" << std::endl;

        // Write String messages
        for (int i = 0; i < 10; ++i) {
            rosbag_io::std_msgs::String str_msg;
            str_msg.data = "MCAP message number " + std::to_string(i + 1);

            // Serialize using CDR
            std::vector<std::byte> buffer = rosbag_io::serialization::serialize_cdr(str_msg);

            mcap::Message msg;
            msg.channelId = string_channel.id;
            msg.sequence = i;
            msg.logTime = start_time + static_cast<uint64_t>(i * 5) * 1000000000ULL;
            msg.publishTime = msg.logTime;
            msg.data = buffer.data();
            msg.dataSize = buffer.size();

            mcap::Status status = writer.write(msg);
            if (!status.ok()) {
                throw std::runtime_error("Failed to write output file: " + output_file);
            }
        }
        std::cout << "  Wrote 10 String messages" << std::endl;

        // Close the writer
        writer.close();

        out.close();

        std::cout << "\nMCAP file created successfully!" << std::endl;
        std::cout << "  File: " << output_file << std::endl;

        return 0;
    } catch (const std::exception &e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return -1;
    }
}
