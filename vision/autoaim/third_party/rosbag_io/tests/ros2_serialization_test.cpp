/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/message/ros2_messages.hpp"
#include "rosbag_io/serialization/cdr_serialization.hpp"
#include "rosbag_io/serialization/ros2_messages_serialization.hpp"
#include <gtest/gtest.h>
#include <vector>

namespace {

    TEST(Ros2SerializationTest, BuiltinInterfaces_Time) {
        rosbag_io::builtin_interfaces::Time t1;
        t1.sec = 12345;
        t1.nanosec = 678901234;

        size_t size = rosbag_io::serialization::calculate_cdr_serialized_size(t1);
        std::vector<std::byte> buffer(size);

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), t1));

        rosbag_io::builtin_interfaces::Time t2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), t2));

        EXPECT_EQ(t1.sec, t2.sec);
        EXPECT_EQ(t1.nanosec, t2.nanosec);
    }

    TEST(Ros2SerializationTest, BuiltinInterfaces_Duration) {
        rosbag_io::builtin_interfaces::Duration d1;
        d1.sec = -123;
        d1.nanosec = 456789000;

        size_t size = rosbag_io::serialization::calculate_cdr_serialized_size(d1);
        std::vector<std::byte> buffer(size);

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), d1));

        rosbag_io::builtin_interfaces::Duration d2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), d2));

        EXPECT_EQ(d1.sec, d2.sec);
        EXPECT_EQ(d1.nanosec, d2.nanosec);
    }

    TEST(Ros2SerializationTest, UniqueIdentifierMsgs_UUID) {
        rosbag_io::unique_identifier_msgs::UUID uuid1;
        for (uint8_t i = 0; i < 16; ++i) {
            uuid1.uuid[i] = i;
        }

        size_t size = rosbag_io::serialization::calculate_cdr_serialized_size(uuid1);
        std::vector<std::byte> buffer(size);

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), uuid1));

        rosbag_io::unique_identifier_msgs::UUID uuid2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), uuid2));

        for (uint8_t i = 0; i < 16; ++i) {
            EXPECT_EQ(uuid1.uuid[i], uuid2.uuid[i]);
        }
    }

    TEST(Ros2SerializationTest, TestInterfaceFiles_BasicTypes_Bool) {
        rosbag_io::test_interface_files::BasicTypes t1;
        t1.bool_value = true;
        t1.byte_value = 42;
        t1.char_value = 'A';
        t1.float32_value = 3.14f;
        t1.float64_value = 2.718;
        t1.int8_value = -128;
        t1.uint8_value = 255;
        t1.int16_value = -32768;
        t1.uint16_value = 65535;
        t1.int32_value = -2147483647;
        t1.uint32_value = 4294967295;
        t1.int64_value = -9223372036854775807LL;
        t1.uint64_value = 18446744073709551615ULL;

        size_t size = rosbag_io::serialization::calculate_cdr_serialized_size(t1);
        std::vector<std::byte> buffer(size);

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), t1));

        rosbag_io::test_interface_files::BasicTypes t2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), t2));

        EXPECT_EQ(t1.bool_value, t2.bool_value);
        EXPECT_EQ(t1.byte_value, t2.byte_value);
        EXPECT_EQ(t1.char_value, t2.char_value);
        EXPECT_FLOAT_EQ(t1.float32_value, t2.float32_value);
        EXPECT_DOUBLE_EQ(t1.float64_value, t2.float64_value);
        EXPECT_EQ(t1.int8_value, t2.int8_value);
        EXPECT_EQ(t1.uint8_value, t2.uint8_value);
        EXPECT_EQ(t1.int16_value, t2.int16_value);
        EXPECT_EQ(t1.uint16_value, t2.uint16_value);
        EXPECT_EQ(t1.int32_value, t2.int32_value);
        EXPECT_EQ(t1.uint32_value, t2.uint32_value);
        EXPECT_EQ(t1.int64_value, t2.int64_value);
        EXPECT_EQ(t1.uint64_value, t2.uint64_value);
    }

    TEST(Ros2SerializationTest, TestInterfaceFiles_BasicTypes_False) {
        rosbag_io::test_interface_files::BasicTypes t1;
        t1.bool_value = false;
        t1.float32_value = 0.0f;
        t1.float64_value = 0.0;

        size_t size = rosbag_io::serialization::calculate_cdr_serialized_size(t1);
        std::vector<std::byte> buffer(size);

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), t1));

        rosbag_io::test_interface_files::BasicTypes t2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), t2));

        EXPECT_EQ(t1.bool_value, t2.bool_value);
        EXPECT_EQ(t1.float32_value, t2.float32_value);
        EXPECT_EQ(t1.float64_value, t2.float64_value);
    }

    TEST(Ros2SerializationTest, TestInterfaceFiles_Defaults) {
        rosbag_io::test_interface_files::Defaults d1;
        d1.bool_value = true;
        d1.byte_value = 50;
        d1.char_value = 100;
        d1.float32_value = 1.125f;
        d1.float64_value = 1.125;
        d1.int8_value = -50;
        d1.uint8_value = 200;
        d1.int16_value = -1000;
        d1.uint16_value = 2000;
        d1.int32_value = -30000;
        d1.uint32_value = 60000;
        d1.int64_value = -40000000;
        d1.uint64_value = 50000000;

        size_t size = rosbag_io::serialization::calculate_cdr_serialized_size(d1);
        std::vector<std::byte> buffer(size);

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), d1));

        rosbag_io::test_interface_files::Defaults d2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), d2));

        EXPECT_EQ(d1.bool_value, d2.bool_value);
        EXPECT_EQ(d1.byte_value, d2.byte_value);
        EXPECT_EQ(d1.char_value, d2.char_value);
        EXPECT_FLOAT_EQ(d1.float32_value, d2.float32_value);
        EXPECT_DOUBLE_EQ(d1.float64_value, d2.float64_value);
        EXPECT_EQ(d1.int8_value, d2.int8_value);
        EXPECT_EQ(d1.uint8_value, d2.uint8_value);
        EXPECT_EQ(d1.int16_value, d2.int16_value);
        EXPECT_EQ(d1.uint16_value, d2.uint16_value);
        EXPECT_EQ(d1.int32_value, d2.int32_value);
        EXPECT_EQ(d1.uint32_value, d2.uint32_value);
        EXPECT_EQ(d1.int64_value, d2.int64_value);
        EXPECT_EQ(d1.uint64_value, d2.uint64_value);
    }

    TEST(Ros2SerializationTest, TestInterfaceFiles_Nested) {
        rosbag_io::test_interface_files::Nested n1;
        n1.basic_types_value.bool_value = true;
        n1.basic_types_value.int32_value = 12345;

        size_t size = rosbag_io::serialization::calculate_cdr_serialized_size(n1);
        std::vector<std::byte> buffer(size);

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), n1));

        rosbag_io::test_interface_files::Nested n2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), n2));

        EXPECT_EQ(n1.basic_types_value.int32_value, n2.basic_types_value.int32_value);
        EXPECT_EQ(n1.basic_types_value.bool_value, n2.basic_types_value.bool_value);
    }

    TEST(Ros2SerializationTest, TestInterfaceFiles_Strings) {
        rosbag_io::test_interface_files::Strings s1;
        s1.string_value = "Hello, ROS2!";
        s1.bounded_string_value = "Bounded";

        size_t size = rosbag_io::serialization::calculate_cdr_serialized_size(s1);
        std::vector<std::byte> buffer(size);

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), s1));

        rosbag_io::test_interface_files::Strings s2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), s2));

        EXPECT_EQ(s1.string_value, s2.string_value);
        EXPECT_EQ(s1.bounded_string_value, s2.bounded_string_value);
    }

    TEST(Ros2SerializationTest, TestInterfaceFiles_Arrays) {
        rosbag_io::test_interface_files::Arrays a1;
        a1.bool_values = {true, false, true};
        a1.int32_values = {1, 2, 3};
        a1.float64_values = {1.1, 2.2, 3.3};
        a1.string_values = {"x", "y", "z"};
        a1.basic_types_values[0].int32_value = 100;
        a1.basic_types_values[1].int32_value = 200;
        a1.basic_types_values[2].int32_value = 300;

        size_t size = rosbag_io::serialization::calculate_cdr_serialized_size(a1);
        std::vector<std::byte> buffer(size);

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), a1));

        rosbag_io::test_interface_files::Arrays a2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), a2));

        EXPECT_EQ(a1.bool_values.size(), a2.bool_values.size());
        for (size_t i = 0; i < a1.bool_values.size(); ++i) {
            EXPECT_EQ(a1.bool_values[i], a2.bool_values[i]);
        }
        EXPECT_EQ(a1.int32_values.size(), a2.int32_values.size());
        for (size_t i = 0; i < a1.int32_values.size(); ++i) {
            EXPECT_EQ(a1.int32_values[i], a2.int32_values[i]);
        }
        EXPECT_EQ(a1.float64_values.size(), a2.float64_values.size());
        for (size_t i = 0; i < a1.float64_values.size(); ++i) {
            EXPECT_DOUBLE_EQ(a1.float64_values[i], a2.float64_values[i]);
        }
        EXPECT_EQ(a1.string_values.size(), a2.string_values.size());
        for (size_t i = 0; i < a1.string_values.size(); ++i) {
            EXPECT_EQ(a1.string_values[i], a2.string_values[i]);
        }
        EXPECT_EQ(a1.basic_types_values.size(), a2.basic_types_values.size());
        EXPECT_EQ(a1.basic_types_values[0].int32_value, a2.basic_types_values[0].int32_value);
    }

    TEST(Ros2SerializationTest, TestInterfaceFiles_UnboundedSequences) {
        rosbag_io::test_interface_files::UnboundedSequences us1;
        us1.bool_values = {true, false, true};
        us1.int32_values = {1, 2, 3};
        us1.string_values = {"a", "b", "c", "d"};
        us1.basic_types_values.resize(2);
        us1.basic_types_values[0].int64_value = 100;
        us1.basic_types_values[1].int64_value = 200;

        size_t size = rosbag_io::serialization::calculate_cdr_serialized_size(us1);
        std::vector<std::byte> buffer(size);

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), us1));

        rosbag_io::test_interface_files::UnboundedSequences us2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), us2));

        EXPECT_EQ(us1.bool_values.size(), us2.bool_values.size());
        EXPECT_EQ(us1.int32_values.size(), us2.int32_values.size());
        EXPECT_EQ(us1.string_values.size(), us2.string_values.size());
        EXPECT_EQ(us1.basic_types_values.size(), us2.basic_types_values.size());
    }

    TEST(Ros2SerializationTest, TestInterfaceFiles_BoundedSequences) {
        rosbag_io::test_interface_files::BoundedSequences bs1;
        bs1.bool_values = {true, false, true};
        bs1.int32_values = {1, 2, 3};
        bs1.string_values = {"x", "y", "z"};
        bs1.basic_types_values.resize(2);
        bs1.basic_types_values[0].int32_value = 10;
        bs1.basic_types_values[1].int32_value = 20;

        size_t size = rosbag_io::serialization::calculate_cdr_serialized_size(bs1);
        std::vector<std::byte> buffer(size);

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), bs1));

        rosbag_io::test_interface_files::BoundedSequences bs2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), bs2));

        EXPECT_EQ(bs1.bool_values.size(), bs2.bool_values.size());
        EXPECT_EQ(bs1.int32_values.size(), bs2.int32_values.size());
        EXPECT_EQ(bs1.string_values.size(), bs2.string_values.size());
    }

    TEST(Ros2SerializationTest, TestInterfaceFiles_MultiNested) {
        rosbag_io::test_interface_files::MultiNested mn1;
        mn1.array_of_arrays[0].int32_values = {1, 2, 3};
        mn1.array_of_bounded_sequences[0].bool_values = {true, false};
        mn1.array_of_unbounded_sequences[0].string_values = {"a", "b"};

        size_t size = rosbag_io::serialization::calculate_cdr_serialized_size(mn1);
        std::vector<std::byte> buffer(size);

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), mn1));

        rosbag_io::test_interface_files::MultiNested mn2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), mn2));

        EXPECT_EQ(mn1.array_of_arrays[0].int32_values.size(),
                  mn2.array_of_arrays[0].int32_values.size());
        EXPECT_EQ(mn1.array_of_bounded_sequences[0].bool_values.size(),
                  mn2.array_of_bounded_sequences[0].bool_values.size());
    }

}// namespace
