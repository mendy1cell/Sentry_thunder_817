/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/message/ros1_messages.hpp"
#include "rosbag_io/serialization/ros1_messages_serialization.hpp"
#include "rosbag_io/storage/ros1_bag_writer.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>

/**
 * @brief Example program demonstrating how to write ROS1 bag files
 *
 * This example shows:
 * 1. Creating a ROS1 bag file
 * 2. Adding different message types (IMU, Odometry, TF, String)
 * 3. Serializing C++ structures to ROS1 format
 * 4. Writing messages with proper timestamps
 */
int main(int argc, char **argv) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <output_bag_file>" << std::endl;
        std::cerr << std::endl;
        std::cerr << "Example:" << std::endl;
        std::cerr << "  " << argv[0] << " output.bag" << std::endl;
        return -1;
    }

    std::string output_file = argv[1];

    try {
        std::cout << "Creating bag file: " << output_file << std::endl;
        rosbag_io::rosbag::BagWriter writer(output_file);

        // Random number generator for generating sample data
        std::random_device rd;
        std::mt19937 gen(rd());
        std::normal_distribution<double> dist(0.0, 1.0);

        uint32_t start_sec = 1234567890;
        std::cout << "\nWriting sample messages..." << std::endl;

        // Write IMU messages
        uint32_t imu_conn = writer.create_connection("/imu/data", "sensor_msgs/Imu");
        std::cout << "Created connection /imu/data [sensor_msgs/Imu]" << std::endl;

        for (int i = 0; i < 50; ++i) {
            rosbag_io::sensor_msgs::Imu imu;
            imu.header.seq = i;
            imu.header.stamp.sec = start_sec + i;
            imu.header.stamp.nsec = i * 20000000;// 20ms intervals
            imu.header.frame_id = "imu_link";

            // Random quaternion (normalized)
            double x = dist(gen), y = dist(gen), z = dist(gen), w = dist(gen);
            double norm = std::sqrt(x * x + y * y + z * z + w * w);
            imu.orientation.x = x / norm;
            imu.orientation.y = y / norm;
            imu.orientation.z = z / norm;
            imu.orientation.w = w / norm;

            // Angular velocity
            imu.angular_velocity.x = dist(gen) * 0.1;
            imu.angular_velocity.y = dist(gen) * 0.1;
            imu.angular_velocity.z = dist(gen) * 0.1;

            // Linear acceleration
            imu.linear_acceleration.x = dist(gen) * 0.1;
            imu.linear_acceleration.y = dist(gen) * 0.1;
            imu.linear_acceleration.z = 9.81 + dist(gen) * 0.1;// Include gravity

            auto data = rosbag_io::ros::serialization::serialize(imu);
            writer.write_message(imu_conn, imu.header.stamp.sec, imu.header.stamp.nsec, data);
        }
        std::cout << "  Wrote 50 IMU messages" << std::endl;

        // Write Odometry messages
        uint32_t odom_conn = writer.create_connection("/odom", "nav_msgs/Odometry");
        std::cout << "Created connection /odom [nav_msgs/Odometry]" << std::endl;

        for (int i = 0; i < 50; ++i) {
            rosbag_io::nav_msgs::Odometry odom;
            odom.header.seq = i;
            odom.header.stamp.sec = start_sec + i;
            odom.header.stamp.nsec = i * 20000000;
            odom.header.frame_id = "odom";
            odom.child_frame_id = "base_link";

            // Position (moving forward)
            odom.pose.pose.position.x = i * 0.1;
            odom.pose.pose.position.y = dist(gen) * 0.01;
            odom.pose.pose.position.z = 0.0;

            // Orientation (facing forward)
            odom.pose.pose.orientation.x = 0.0;
            odom.pose.pose.orientation.y = 0.0;
            odom.pose.pose.orientation.z = 0.0;
            odom.pose.pose.orientation.w = 1.0;


            // Velocity
            odom.twist.twist.linear.x = 0.5;// 0.5 m/s
            odom.twist.twist.linear.y = 0.0;
            odom.twist.twist.linear.z = 0.0;
            odom.twist.twist.angular.x = 0.0;
            odom.twist.twist.angular.y = 0.0;
            odom.twist.twist.angular.z = 0.0;

            auto data = rosbag_io::ros::serialization::serialize(odom);
            writer.write_message(odom_conn, odom.header.stamp.sec, odom.header.stamp.nsec, data);
        }
        std::cout << "  Wrote 50 Odometry messages" << std::endl;

        // Write TF messages
        uint32_t tf_conn = writer.create_connection("/tf", "tf2_msgs/TFMessage");
        std::cout << "Created connection /tf [tf2_msgs/TFMessage]" << std::endl;

        for (int i = 0; i < 50; ++i) {
            rosbag_io::tf2_msgs::TFMessage tf_msg;
            rosbag_io::geometry_msgs::TransformStamped transform;
            transform.header.seq = i;
            transform.header.stamp.sec = start_sec + i;
            transform.header.stamp.nsec = i * 20000000;
            transform.header.frame_id = "odom";
            transform.child_frame_id = "base_link";

            transform.transform.translation.x = i * 0.1;
            transform.transform.translation.y = 0.0;
            transform.transform.translation.z = 0.0;

            transform.transform.rotation.x = 0.0;
            transform.transform.rotation.y = 0.0;
            transform.transform.rotation.z = 0.0;
            transform.transform.rotation.w = 1.0;

            tf_msg.transforms.push_back(transform);

            auto data = rosbag_io::ros::serialization::serialize(tf_msg);
            writer.write_message(tf_conn, transform.header.stamp.sec, transform.header.stamp.nsec, data);
        }
        std::cout << "  Wrote 50 TF messages" << std::endl;

        // Write String messages
        uint32_t string_conn = writer.create_connection("/info", "std_msgs/String");
        std::cout << "Created connection /info [std_msgs/String]" << std::endl;

        for (int i = 0; i < 10; ++i) {
            rosbag_io::std_msgs::String str_msg;
            str_msg.data = "Sample message number " + std::to_string(i + 1);

            auto data = rosbag_io::ros::serialization::serialize(str_msg);
            writer.write_message(string_conn, start_sec + i * 5, 0, data);
        }
        std::cout << "  Wrote 10 String messages" << std::endl;

        // Close the bag file (this writes the final header and index)
        writer.close();

        std::cout << "\nBag file created successfully!" << std::endl;
        std::cout << "  File: " << output_file << std::endl;
        std::cout << "  Connections: " << writer.connection_count() << std::endl;
        std::cout << "  Total messages: " << writer.message_count() << std::endl;

        auto time_range = writer.time_range();
        std::cout << "  Time range: " << (time_range.first / 1000000000) << "."
                  << std::setfill('0') << std::setw(9) << (time_range.first % 1000000000) << " - "
                  << (time_range.second / 1000000000) << "."
                  << std::setw(9) << (time_range.second % 1000000000) << std::endl;

        return 0;
    } catch (const std::exception &e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return -1;
    }
}
