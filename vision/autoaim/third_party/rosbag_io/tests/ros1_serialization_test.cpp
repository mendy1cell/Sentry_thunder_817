/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/message/ros1_messages.hpp"
#include "rosbag_io/serialization/ros1_messages_serialization.hpp"
#include "rosbag_io/serialization/ros1_serialization.hpp"
#include <gtest/gtest.h>
#include <vector>

using namespace rosbag_io;
using namespace rosbag_io::ros;

TEST(Ros1SerializationTest, BasicTypes_Time) {
    rosbag_io::std_msgs::Time t1;
    t1.data.sec = 12345;
    t1.data.nsec = 67890;
    uint32_t size = serializationLength(t1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, t1);

    rosbag_io::std_msgs::Time t2;
    IStream istream(buffer.data(), size);
    deserialize(istream, t2);

    EXPECT_EQ(t1.data.sec, t2.data.sec);
    EXPECT_EQ(t1.data.nsec, t2.data.nsec);
}

TEST(Ros1SerializationTest, BasicTypes_Duration) {
    rosbag_io::std_msgs::Duration d1;
    d1.data.sec = 123;
    d1.data.nsec = 456;
    uint32_t size = serializationLength(d1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, d1);

    rosbag_io::std_msgs::Duration d2;
    IStream istream(buffer.data(), size);
    deserialize(istream, d2);

    EXPECT_EQ(d1.data.sec, d2.data.sec);
    EXPECT_EQ(d1.data.nsec, d2.data.nsec);
}

TEST(Ros1SerializationTest, BasicTypes_Int32) {
    rosbag_io::std_msgs::Int32 i1;
    i1.data = -12345;
    uint32_t size = serializationLength(i1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, i1);

    rosbag_io::std_msgs::Int32 i2;
    IStream istream(buffer.data(), size);
    deserialize(istream, i2);

    EXPECT_EQ(i1.data, i2.data);
}

TEST(Ros1SerializationTest, BasicTypes_Float64) {
    rosbag_io::std_msgs::Float64 f1;
    f1.data = 3.1415926535;
    uint32_t size = serializationLength(f1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, f1);

    rosbag_io::std_msgs::Float64 f2;
    IStream istream(buffer.data(), size);
    deserialize(istream, f2);

    EXPECT_NEAR(f1.data, f2.data, 1e-10);
}

TEST(Ros1SerializationTest, BasicTypes_String) {
    rosbag_io::std_msgs::String s1;
    s1.data = "Hello, ROS1!";
    uint32_t size = serializationLength(s1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, s1);

    rosbag_io::std_msgs::String s2;
    IStream istream(buffer.data(), size);
    deserialize(istream, s2);

    EXPECT_EQ(s1.data, s2.data);
}

TEST(Ros1SerializationTest, Header) {
    rosbag_io::std_msgs::Header h1;
    h1.seq = 42;
    h1.stamp.sec = 1234567890;
    h1.stamp.nsec = 123456789;
    h1.frame_id = "base_link";

    uint32_t size = serializationLength(h1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, h1);

    rosbag_io::std_msgs::Header h2;
    IStream istream(buffer.data(), size);
    deserialize(istream, h2);

    EXPECT_EQ(h1.seq, h2.seq);
    EXPECT_EQ(h1.stamp.sec, h2.stamp.sec);
    EXPECT_EQ(h1.stamp.nsec, h2.stamp.nsec);
    EXPECT_EQ(h1.frame_id, h2.frame_id);
}

TEST(Ros1SerializationTest, GeometryMsgs_Point) {
    rosbag_io::geometry_msgs::Point p1;
    p1.x = 1.0;
    p1.y = 2.0;
    p1.z = 3.0;

    uint32_t size = serializationLength(p1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, p1);

    rosbag_io::geometry_msgs::Point p2;
    IStream istream(buffer.data(), size);
    deserialize(istream, p2);

    EXPECT_DOUBLE_EQ(p1.x, p2.x);
    EXPECT_DOUBLE_EQ(p1.y, p2.y);
    EXPECT_DOUBLE_EQ(p1.z, p2.z);
}

TEST(Ros1SerializationTest, GeometryMsgs_Quaternion) {
    rosbag_io::geometry_msgs::Quaternion q1;
    q1.x = 0.1;
    q1.y = 0.2;
    q1.z = 0.3;
    q1.w = 0.9;

    uint32_t size = serializationLength(q1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, q1);

    rosbag_io::geometry_msgs::Quaternion q2;
    IStream istream(buffer.data(), size);
    deserialize(istream, q2);

    EXPECT_DOUBLE_EQ(q1.x, q2.x);
    EXPECT_DOUBLE_EQ(q1.y, q2.y);
    EXPECT_DOUBLE_EQ(q1.z, q2.z);
    EXPECT_DOUBLE_EQ(q1.w, q2.w);
}

TEST(Ros1SerializationTest, GeometryMsgs_PoseStamped) {
    rosbag_io::geometry_msgs::PoseStamped ps1;
    ps1.header.seq = 1;
    ps1.header.stamp.sec = 100;
    ps1.header.stamp.nsec = 200;
    ps1.header.frame_id = "map";
    ps1.pose.position.x = 5.0;
    ps1.pose.position.y = 10.0;
    ps1.pose.position.z = 0.0;
    ps1.pose.orientation.w = 1.0;

    uint32_t size = serializationLength(ps1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, ps1);

    rosbag_io::geometry_msgs::PoseStamped ps2;
    IStream istream(buffer.data(), size);
    deserialize(istream, ps2);

    EXPECT_EQ(ps1.header.seq, ps2.header.seq);
    EXPECT_EQ(ps1.header.frame_id, ps2.header.frame_id);
    EXPECT_DOUBLE_EQ(ps1.pose.position.x, ps2.pose.position.x);
    EXPECT_DOUBLE_EQ(ps1.pose.position.y, ps2.pose.position.y);
}

TEST(Ros1SerializationTest, GeometryMsgs_Twist) {
    rosbag_io::geometry_msgs::Twist t1;
    t1.linear.x = 1.5;
    t1.linear.y = 0.5;
    t1.linear.z = 0.0;
    t1.angular.x = 0.0;
    t1.angular.y = 0.0;
    t1.angular.z = 0.2;

    uint32_t size = serializationLength(t1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, t1);

    rosbag_io::geometry_msgs::Twist t2;
    IStream istream(buffer.data(), size);
    deserialize(istream, t2);

    EXPECT_DOUBLE_EQ(t1.linear.x, t2.linear.x);
    EXPECT_DOUBLE_EQ(t1.linear.y, t2.linear.y);
    EXPECT_DOUBLE_EQ(t1.angular.z, t2.angular.z);
}

TEST(Ros1SerializationTest, NavMsgs_Odometry) {
    rosbag_io::nav_msgs::Odometry odom1;
    odom1.header.seq = 10;
    odom1.header.stamp.sec = 1000;
    odom1.header.stamp.nsec = 0;
    odom1.header.frame_id = "odom";
    odom1.child_frame_id = "base_link";
    odom1.pose.pose.position.x = 1.0;
    odom1.pose.pose.position.y = 2.0;
    odom1.pose.pose.position.z = 0.0;
    odom1.pose.pose.orientation.w = 1.0;
    odom1.twist.twist.linear.x = 0.5;
    odom1.twist.twist.angular.z = 0.1;

    uint32_t size = serializationLength(odom1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, odom1);

    rosbag_io::nav_msgs::Odometry odom2;
    IStream istream(buffer.data(), size);
    deserialize(istream, odom2);

    EXPECT_EQ(odom1.header.seq, odom2.header.seq);
    EXPECT_EQ(odom1.header.frame_id, odom2.header.frame_id);
    EXPECT_EQ(odom1.child_frame_id, odom2.child_frame_id);
    EXPECT_DOUBLE_EQ(odom1.pose.pose.position.x, odom2.pose.pose.position.x);
    EXPECT_DOUBLE_EQ(odom1.twist.twist.linear.x, odom2.twist.twist.linear.x);
}

TEST(Ros1SerializationTest, Tf2Msgs_TFMessage) {
    rosbag_io::tf2_msgs::TFMessage tf1;
    tf1.transforms.resize(1);
    tf1.transforms[0].header.seq = 1;
    tf1.transforms[0].header.stamp.sec = 500;
    tf1.transforms[0].header.stamp.nsec = 0;
    tf1.transforms[0].header.frame_id = "world";
    tf1.transforms[0].child_frame_id = "map";
    tf1.transforms[0].transform.translation.x = 0.0;
    tf1.transforms[0].transform.translation.y = 0.0;
    tf1.transforms[0].transform.translation.z = 0.0;
    tf1.transforms[0].transform.rotation.w = 1.0;

    uint32_t size = serializationLength(tf1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, tf1);

    rosbag_io::tf2_msgs::TFMessage tf2;
    IStream istream(buffer.data(), size);
    deserialize(istream, tf2);

    EXPECT_EQ(tf1.transforms.size(), tf2.transforms.size());
    EXPECT_EQ(tf1.transforms[0].header.frame_id, tf2.transforms[0].header.frame_id);
    EXPECT_EQ(tf1.transforms[0].child_frame_id, tf2.transforms[0].child_frame_id);
}

TEST(Ros1SerializationTest, VectorSerialization_Path) {
    rosbag_io::nav_msgs::Path path1;
    path1.header.seq = 1;
    path1.header.stamp.sec = 1000;
    path1.header.stamp.nsec = 0;
    path1.header.frame_id = "map";
    path1.poses.resize(3);
    for (size_t i = 0; i < 3; ++i) {
        path1.poses[i].header.seq = static_cast<uint32_t>(i);
        path1.poses[i].pose.position.x = static_cast<double>(i);
        path1.poses[i].pose.position.y = static_cast<double>(i * 2);
        path1.poses[i].pose.orientation.w = 1.0;
    }

    uint32_t size = serializationLength(path1);
    std::vector<uint8_t> buffer(size);

    OStream ostream(buffer.data(), size);
    serialize(ostream, path1);

    rosbag_io::nav_msgs::Path path2;
    IStream istream(buffer.data(), size);
    deserialize(istream, path2);

    EXPECT_EQ(path1.header.frame_id, path2.header.frame_id);
    EXPECT_EQ(path1.poses.size(), path2.poses.size());
    EXPECT_DOUBLE_EQ(path1.poses[0].pose.position.x, path2.poses[0].pose.position.x);
    EXPECT_DOUBLE_EQ(path1.poses[2].pose.position.y, path2.poses[2].pose.position.y);
}
