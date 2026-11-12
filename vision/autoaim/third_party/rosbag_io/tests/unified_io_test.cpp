/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/reader.hpp"
#include "rosbag_io/writer.hpp"
#include <array>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <map>

namespace rosbag_io {

    namespace {

        struct ExpectedMessage {
            std::string topic;
            uint64_t receive_timestamp;
            uint64_t send_timestamp;
            uint32_t sequence;
            std::vector<std::byte> data;
        };

        std::vector<TopicMetadata> test_topics() {
            return {{.name = "/imu",
                     .type = "sensor_msgs/msg/Imu",
                     .serialization_format = "cdr",
                     .offered_qos_profiles = "test_qos_profile",
                     .type_description_hash = "RIHS01_test_imu",
                     .schema_encoding = "ros2msg",
                     .schema_data = "std_msgs/Header header\ngeometry_msgs/Vector3 angular_velocity",
                     .md5sum = "test_imu_md5"},
                    {.name = "/points",
                     .type = "sensor_msgs/msg/PointCloud2",
                     .serialization_format = "cdr",
                     .offered_qos_profiles = "",
                     .type_description_hash = "RIHS01_test_points",
                     .schema_encoding = "ros2msg",
                     .schema_data = "std_msgs/Header header\nuint32 height\nuint32 width",
                     .md5sum = "test_points_md5"},
                    {.name = "/odom",
                     .type = "nav_msgs/msg/Odometry",
                     .serialization_format = "cdr",
                     .offered_qos_profiles = "",
                     .type_description_hash = "RIHS01_test_odom",
                     .schema_encoding = "ros2msg",
                     .schema_data = "std_msgs/Header header\nstring child_frame_id",
                     .md5sum = "test_odom_md5"}};
        }

        std::vector<ExpectedMessage> test_messages() {
            std::vector<ExpectedMessage> result;
            constexpr std::array<const char *, 3> topics = {
                    "/imu", "/points", "/odom"};
            for (uint32_t index = 0; index < 120; ++index) {
                std::vector<std::byte> data(1 + index % 37);
                for (size_t byte = 0; byte < data.size(); ++byte) {
                    data[byte] = static_cast<std::byte>((index * 31 + byte * 17) & 0xff);
                }
                result.push_back({.topic = topics[index % topics.size()],
                                  .receive_timestamp = 1'000'000 + index * 101,
                                  .send_timestamp = 999'000 + index * 101,
                                  .sequence = index,
                                  .data = std::move(data)});
            }
            return result;
        }

        std::filesystem::path test_path(const std::string &name) {
            const std::filesystem::path directory =
                    std::filesystem::temp_directory_path() / "rosbag_io_unified_test";
            std::filesystem::create_directories(directory);
            const std::filesystem::path path = directory / name;
            std::filesystem::remove(path);
            return path;
        }

        void verify_round_trip(BagFormat format, Compression compression,
                               const std::string &filename) {
            const std::filesystem::path path = test_path(filename);
            const std::vector<TopicMetadata> expected_topics = test_topics();
            const std::vector<ExpectedMessage> expected_messages = test_messages();
            {
                Writer writer(path.string(), {.format = format,
                                              .compression = compression,
                                              .chunk_size = 512,
                                              .profile = "ros2"});
                EXPECT_EQ(writer.format(), format);
                for (const TopicMetadata &topic: expected_topics) {
                    EXPECT_GT(writer.add_topic(topic), 0U);
                }
                for (const ExpectedMessage &message: expected_messages) {
                    writer.write({.topic_name = message.topic,
                                  .receive_timestamp = message.receive_timestamp,
                                  .send_timestamp = message.send_timestamp,
                                  .sequence = message.sequence,
                                  .data = message.data});
                }
                writer.close();
            }

            Reader reader(path.string());
            EXPECT_EQ(reader.format(), format);
            ASSERT_EQ(reader.topics().size(), expected_topics.size());
            EXPECT_EQ(reader.message_count(), expected_messages.size());
            ASSERT_TRUE(reader.time_range().has_value());
            EXPECT_EQ(reader.time_range()->first,
                      expected_messages.front().receive_timestamp);
            EXPECT_EQ(reader.time_range()->second,
                      expected_messages.back().receive_timestamp);
            std::map<std::string, TopicMetadata> actual_topics;
            for (const TopicMetadata &topic: reader.topics()) {
                actual_topics.emplace(topic.name, topic);
            }
            for (const TopicMetadata &expected: expected_topics) {
                ASSERT_TRUE(actual_topics.contains(expected.name));
                EXPECT_EQ(actual_topics.at(expected.name).type, expected.type);
                EXPECT_EQ(actual_topics.at(expected.name).serialization_format,
                          format == BagFormat::Ros1Bag ? "ros1" : "cdr");
                EXPECT_EQ(actual_topics.at(expected.name).schema_data,
                          expected.schema_data);
                if (format != BagFormat::Ros1Bag) {
                    EXPECT_EQ(actual_topics.at(expected.name).offered_qos_profiles,
                              expected.offered_qos_profiles);
                }
            }

            const std::optional<SerializedMessage> first_points =
                    reader.read_first("/points");
            ASSERT_TRUE(first_points.has_value());
            EXPECT_EQ(first_points->topic_name, "/points");
            EXPECT_EQ(first_points->receive_timestamp,
                      expected_messages[1].receive_timestamp);
            EXPECT_EQ(first_points->data, expected_messages[1].data);

            size_t message_index = 0;
            size_t payload_bytes = 0;
            while (reader.has_next()) {
                ASSERT_LT(message_index, expected_messages.size());
                const SerializedMessage actual = reader.read_next();
                const ExpectedMessage &expected = expected_messages[message_index++];
                EXPECT_EQ(actual.topic_name, expected.topic);
                EXPECT_EQ(actual.receive_timestamp, expected.receive_timestamp);
                if (format == BagFormat::Mcap) {
                    EXPECT_EQ(actual.send_timestamp, expected.send_timestamp);
                    EXPECT_EQ(actual.sequence, expected.sequence);
                }
                EXPECT_EQ(actual.data, expected.data);
                payload_bytes += actual.data.size();
            }
            EXPECT_EQ(message_index, expected_messages.size());
            EXPECT_EQ(payload_bytes, 2154U);
            EXPECT_FALSE(reader.has_next());
            EXPECT_FALSE(reader.has_next());
            EXPECT_THROW(reader.read_next(), std::out_of_range);

            const size_t seek_index = 57;
            reader.seek(expected_messages[seek_index].receive_timestamp);
            ASSERT_TRUE(reader.has_next());
            const SerializedMessage after_seek = reader.read_next();
            EXPECT_EQ(after_seek.topic_name, expected_messages[seek_index].topic);
            EXPECT_EQ(after_seek.receive_timestamp,
                      expected_messages[seek_index].receive_timestamp);
            EXPECT_EQ(after_seek.data, expected_messages[seek_index].data);
        }

    }// namespace

    TEST(UnifiedRosbagIo, Ros1BagRoundTripAndSignatureDetection) {
        verify_round_trip(BagFormat::Ros1Bag, Compression::None, "ros1.data");
    }

    TEST(UnifiedRosbagIo, Ros2SqliteRoundTripAndSignatureDetection) {
        verify_round_trip(BagFormat::Ros2Sqlite, Compression::None, "sqlite.data");
    }

    TEST(UnifiedRosbagIo, McapUncompressedRoundTripAndSignatureDetection) {
        verify_round_trip(BagFormat::Mcap, Compression::None, "mcap_none.data");
    }

    TEST(UnifiedRosbagIo, McapZstdRoundTripAndSignatureDetection) {
        verify_round_trip(BagFormat::Mcap, Compression::Zstd, "mcap_zstd.data");
    }

    TEST(UnifiedRosbagIo, McapLz4RoundTripAndSignatureDetection) {
        verify_round_trip(BagFormat::Mcap, Compression::Lz4, "mcap_lz4.data");
    }

    TEST(UnifiedRosbagIo, RejectsUnknownInputAndOutputFormats) {
        const std::filesystem::path unknown = test_path("unknown.data");
        {
            std::ofstream stream(unknown);
            stream << "not a rosbag";
        }
        EXPECT_THROW(Reader reader(unknown.string()), std::runtime_error);
        EXPECT_THROW(Writer writer((unknown.parent_path() / "output.unknown").string()),
                     std::invalid_argument);
    }

    TEST(UnifiedRosbagIo, InfersOutputExtensionCaseInsensitively) {
        const std::filesystem::path path = test_path("uppercase.MCAP");
        Writer writer(path.string());
        EXPECT_EQ(writer.format(), BagFormat::Mcap);
        writer.close();
    }

    TEST(UnifiedRosbagIo, ReplacesExistingSqliteOutput) {
        const std::filesystem::path path = test_path("replace.db3");
        const TopicMetadata topic{.name = "/data",
                                  .type = "example_msgs/msg/Bytes",
                                  .serialization_format = "cdr"};
        for (int pass = 0; pass < 2; ++pass) {
            Writer writer(path.string());
            writer.add_topic(topic);
            writer.write({.topic_name = topic.name,
                          .receive_timestamp = static_cast<uint64_t>(pass + 1),
                          .data = {std::byte{static_cast<unsigned char>(pass)}}});
            writer.close();
        }

        Reader reader(path.string());
        ASSERT_EQ(reader.message_count(), 1U);
        ASSERT_TRUE(reader.has_next());
        EXPECT_EQ(reader.read_next().receive_timestamp, 2U);
    }

}// namespace rosbag_io
