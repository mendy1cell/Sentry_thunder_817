/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/serialization/cdr_serialization.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <string>

namespace {

    // Use a large enough buffer for all tests
    constexpr size_t LARGE_BUFFER_SIZE = 16384;

    template<typename T>
    bool testSerializeDeserialize(const T &value1, T &value2) {
        std::vector<std::byte> buffer(LARGE_BUFFER_SIZE);
        return rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), value1) &&
               rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), value2);
    }

    template<typename T>
    bool testSerializeDeserializeCompare(const T &value1) {
        std::vector<std::byte> buffer(LARGE_BUFFER_SIZE);
        T value2;
        return rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), value1) &&
               rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), value2) &&
               (value1 == value2);
    }

    // Specialization for floating point types
    template<typename T>
    bool testSerializeDeserializeCompareFloat(const T &value1, T &value2) {
        std::vector<std::byte> buffer(LARGE_BUFFER_SIZE);
        return rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), value1) &&
               rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), value2);
    }

    // Specialization for std::array
    template<typename T, size_t N>
    bool testSerializeDeserializeCompareArray(const std::array<T, N> &value1, std::array<T, N> &value2) {
        std::vector<std::byte> buffer(LARGE_BUFFER_SIZE);
        return rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), value1) &&
               rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), value2) &&
               (value1 == value2);
    }

    // Specialization for std::vector
    template<typename T>
    bool testSerializeDeserializeCompareVector(const std::vector<T> &value1, std::vector<T> &value2) {
        std::vector<std::byte> buffer(LARGE_BUFFER_SIZE);
        return rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), value1) &&
               rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), value2) &&
               (value1 == value2);
    }

    // Specialization for std::string (uses std::string comparison)
    bool testSerializeDeserializeCompareString(const std::string &value1) {
        std::vector<std::byte> buffer(LARGE_BUFFER_SIZE);
        std::string value2;
        return rosbag_io::serialization::serialize_cdr(buffer.data(), buffer.size(), value1) &&
               rosbag_io::serialization::deserialize_cdr(buffer.data(), buffer.size(), value2) &&
               (value1 == value2);
    }

    TEST(CdrSerializationTest, Primitive_Int32) {
        int32_t value1 = 12345;
        int32_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_Int32_Negative) {
        int32_t value1 = -99999;
        int32_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_UInt32) {
        uint32_t value1 = 4294967295u;
        uint32_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_Int64) {
        int64_t value1 = 9223372036854775807LL;
        int64_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_UInt64) {
        uint64_t value1 = 18446744073709551615ULL;
        uint64_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_Float) {
        float value1 = 3.14159265f;
        float value2 = 0.0f;
        ASSERT_TRUE(testSerializeDeserializeCompareFloat(value1, value2));
        EXPECT_FLOAT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_Double) {
        double value1 = 2.718281828459045;
        double value2 = 0.0;
        ASSERT_TRUE(testSerializeDeserializeCompareFloat(value1, value2));
        EXPECT_DOUBLE_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_Bool_True) {
        bool value1 = true;
        bool value2 = false;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_Bool_False) {
        bool value1 = false;
        bool value2 = true;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_Char) {
        char value1 = 'X';
        char value2 = '\0';
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_Int8) {
        int8_t value1 = -127;
        int8_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_UInt8) {
        uint8_t value1 = 255;
        uint8_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_Int16) {
        int16_t value1 = -32768;
        int16_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Primitive_UInt16) {
        uint16_t value1 = 65535;
        uint16_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, String_Empty) {
        ASSERT_TRUE(testSerializeDeserializeCompareString(""));
    }

    TEST(CdrSerializationTest, String_Simple) {
        ASSERT_TRUE(testSerializeDeserializeCompareString("Hello, CDR!"));
    }

    TEST(CdrSerializationTest, String_Long) {
        std::string value1;
        for (int i = 0; i < 1000; ++i) {
            value1 += "test";
        }
        ASSERT_TRUE(testSerializeDeserializeCompareString(value1));
    }

    TEST(CdrSerializationTest, String_Utf8) {
        ASSERT_TRUE(testSerializeDeserializeCompareString("UTF-8: 你好世界 Ñoño café"));
    }

    TEST(CdrSerializationTest, StdArray_Int32) {
        std::array<int32_t, 5> value1 = {1, 2, 3, 4, 5};
        std::array<int32_t, 5> value2 = {};
        ASSERT_TRUE(testSerializeDeserializeCompareArray(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, StdArray_Double) {
        std::array<double, 3> value1 = {1.1, 2.2, 3.3};
        std::array<double, 3> value2 = {};
        ASSERT_TRUE(testSerializeDeserializeCompareArray(value1, value2));
        for (size_t i = 0; i < value1.size(); ++i) {
            EXPECT_DOUBLE_EQ(value1[i], value2[i]);
        }
    }

    TEST(CdrSerializationTest, StdArray_Bool) {
        std::array<bool, 4> value1 = {true, false, true, false};
        std::array<bool, 4> value2 = {};
        ASSERT_TRUE(testSerializeDeserializeCompareArray(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, StdArray_UInt8) {
        std::array<uint8_t, 5> value1 = {0, 128, 255, 64, 32};
        std::array<uint8_t, 5> value2 = {};
        ASSERT_TRUE(testSerializeDeserializeCompareArray(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, StdVector_Int32_Empty) {
        std::vector<int32_t> value1;
        std::vector<int32_t> value2;
        ASSERT_TRUE(testSerializeDeserializeCompareVector(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, StdVector_Int32) {
        std::vector<int32_t> value1 = {100, 200, 300, 400, 500};
        std::vector<int32_t> value2;
        ASSERT_TRUE(testSerializeDeserializeCompareVector(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, StdVector_Double) {
        std::vector<double> value1 = {1.5, 2.5, 3.5, 4.5};
        std::vector<double> value2;
        ASSERT_TRUE(testSerializeDeserializeCompareVector(value1, value2));
        EXPECT_EQ(value1.size(), value2.size());
        for (size_t i = 0; i < value1.size(); ++i) {
            EXPECT_DOUBLE_EQ(value1[i], value2[i]);
        }
    }

    TEST(CdrSerializationTest, StdVector_String) {
        std::vector<std::string> value1 = {"first", "second", "third"};
        std::vector<std::string> value2;
        ASSERT_TRUE(testSerializeDeserializeCompareVector(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, StdVector_Bool) {
        std::vector<bool> value1 = {true, false, true, true, false};
        std::vector<bool> value2;
        ASSERT_TRUE(testSerializeDeserializeCompareVector(value1, value2));
        EXPECT_EQ(value1.size(), value2.size());
        for (size_t i = 0; i < value1.size(); ++i) {
            EXPECT_EQ(value1[i], value2[i]);
        }
    }

    TEST(CdrSerializationTest, StdVector_UInt8) {
        std::vector<uint8_t> value1 = {0, 128, 255, 64, 32};
        std::vector<uint8_t> value2;
        ASSERT_TRUE(testSerializeDeserializeCompareVector(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, StdVector_Int64) {
        std::vector<int64_t> value1 = {100000000000LL, 200000000000LL, 300000000000LL};
        std::vector<int64_t> value2;
        ASSERT_TRUE(testSerializeDeserializeCompareVector(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, StdVector_UInt64) {
        std::vector<uint64_t> value1 = {100000000000ULL, 200000000000ULL, 300000000000ULL};
        std::vector<uint64_t> value2;
        ASSERT_TRUE(testSerializeDeserializeCompareVector(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, LargeVector) {
        std::vector<int32_t> value1(1000);
        for (int i = 0; i < 1000; ++i) {
            value1[i] = i;
        }
        std::vector<int32_t> value2;
        ASSERT_TRUE(testSerializeDeserializeCompareVector(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, LargeBuffer) {
        std::vector<uint8_t> value1(10000);
        for (size_t i = 0; i < value1.size(); ++i) {
            value1[i] = static_cast<uint8_t>(i % 256);
        }
        std::vector<uint8_t> value2;
        ASSERT_TRUE(testSerializeDeserializeCompareVector(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, ZeroValues) {
        int32_t int_zero = 0;
        int32_t int_result;
        ASSERT_TRUE(testSerializeDeserialize(int_zero, int_result));
        EXPECT_EQ(int_zero, int_result);

        double double_zero = 0.0;
        double double_result;
        ASSERT_TRUE(testSerializeDeserializeCompareFloat(double_zero, double_result));
        EXPECT_DOUBLE_EQ(double_zero, double_result);

        bool bool_zero = false;
        bool bool_result = true;
        ASSERT_TRUE(testSerializeDeserialize(bool_zero, bool_result));
        EXPECT_EQ(bool_zero, bool_result);

        std::string string_zero = "";
        ASSERT_TRUE(testSerializeDeserializeCompareString(string_zero));

        std::vector<int32_t> vector_zero;
        std::vector<int32_t> vector_result = {1, 2, 3};
        ASSERT_TRUE(testSerializeDeserializeCompareVector(vector_zero, vector_result));
        EXPECT_EQ(vector_zero, vector_result);
    }

    TEST(CdrSerializationTest, MultipleSequentialSerialization) {
        int32_t value1 = 42;
        double value2 = 3.14159;
        std::string value3 = "test";

        std::vector<std::byte> buffer(1024);

        size_t offset = 0;
        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data() + offset, buffer.size() - offset, value1));
        offset += 16;// Estimated size

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data() + offset, buffer.size() - offset, value2));
        offset += 16;// Estimated size

        ASSERT_TRUE(rosbag_io::serialization::serialize_cdr(buffer.data() + offset, buffer.size() - offset, value3));
        offset += 32;// Estimated size

        offset = 0;
        int32_t result1;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data() + offset, buffer.size() - offset, result1));
        offset += 16;

        double result2;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data() + offset, buffer.size() - offset, result2));
        offset += 16;

        std::string result3;
        ASSERT_TRUE(rosbag_io::serialization::deserialize_cdr(buffer.data() + offset, buffer.size() - offset, result3));

        EXPECT_EQ(value1, result1);
        EXPECT_DOUBLE_EQ(value2, result2);
        EXPECT_EQ(value3, result3);
    }

    TEST(CdrSerializationTest, SerializeReturnsFalseOnSmallBuffer) {
        std::vector<std::byte> tiny_buffer(1);
        int32_t value = 42;
        EXPECT_FALSE(rosbag_io::serialization::serialize_cdr(tiny_buffer.data(), tiny_buffer.size(), value));
    }

    TEST(CdrSerializationTest, DeserializeReturnsFalseOnSmallBuffer) {
        std::vector<std::byte> tiny_buffer(1);
        int32_t value;
        EXPECT_FALSE(rosbag_io::serialization::deserialize_cdr(tiny_buffer.data(), tiny_buffer.size(), value));
    }

    TEST(CdrSerializationTest, StdArray_Float) {
        std::array<float, 4> value1 = {1.1f, 2.2f, 3.3f, 4.4f};
        std::array<float, 4> value2 = {};
        ASSERT_TRUE(testSerializeDeserializeCompareArray(value1, value2));
        for (size_t i = 0; i < value1.size(); ++i) {
            EXPECT_FLOAT_EQ(value1[i], value2[i]);
        }
    }

    TEST(CdrSerializationTest, StdArray_Char) {
        std::array<char, 4> value1 = {'a', 'b', 'c', 'd'};
        std::array<char, 4> value2 = {};
        ASSERT_TRUE(testSerializeDeserializeCompareArray(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, StdVector_Char) {
        std::vector<char> value1 = {'h', 'e', 'l', 'l', 'o'};
        std::vector<char> value2;
        ASSERT_TRUE(testSerializeDeserializeCompareVector(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, StdVector_Float) {
        std::vector<float> value1 = {1.1f, 2.2f, 3.3f};
        std::vector<float> value2;
        ASSERT_TRUE(testSerializeDeserializeCompareVector(value1, value2));
        EXPECT_EQ(value1.size(), value2.size());
        for (size_t i = 0; i < value1.size(); ++i) {
            EXPECT_FLOAT_EQ(value1[i], value2[i]);
        }
    }

    TEST(CdrSerializationTest, Boundary_Int32_Max) {
        int32_t value1 = std::numeric_limits<int32_t>::max();
        int32_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Boundary_Int32_Min) {
        int32_t value1 = std::numeric_limits<int32_t>::min();
        int32_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Boundary_UInt32_Max) {
        uint32_t value1 = std::numeric_limits<uint32_t>::max();
        uint32_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Boundary_Int64_Max) {
        int64_t value1 = std::numeric_limits<int64_t>::max();
        int64_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

    TEST(CdrSerializationTest, Boundary_Int64_Min) {
        int64_t value1 = std::numeric_limits<int64_t>::min();
        int64_t value2 = 0;
        ASSERT_TRUE(testSerializeDeserialize(value1, value2));
        EXPECT_EQ(value1, value2);
    }

}// namespace
