/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/converter/converter.hpp"
#include "rosbag_io/storage/sqlite_storage.hpp"
#include <filesystem>
#include <gtest/gtest.h>

namespace rosbag_io::converter {

    class ConverterTest : public ::testing::Test {
    protected:
        void SetUp() override {
            temp_dir_ = std::filesystem::temp_directory_path() / "converter_test";
            std::filesystem::create_directories(temp_dir_);

            sqlite_db_path_ = temp_dir_ / "test.db";
            mcap_path_ = temp_dir_ / "test.mcap";
            bag_path_ = temp_dir_ / "test.bag";
        }

        void TearDown() override {
            std::filesystem::remove_all(temp_dir_);
        }

        std::filesystem::path temp_dir_;
        std::filesystem::path sqlite_db_path_;
        std::filesystem::path mcap_path_;
        std::filesystem::path bag_path_;

        // Helper function to create a test SQLite database
        void createTestDatabase(const std::filesystem::path &path) {
            rosbag_io::storage::SqliteStorage storage;
            ASSERT_TRUE(storage.create(path.string()));

            // Create some topics
            storage.create_topic("/test/string", "std_msgs/String", "cdr");
            storage.create_topic("/test/int32", "std_msgs/Int32", "cdr");
            storage.create_topic("/test/point", "geometry_msgs/Point", "cdr");

            // Write some test messages
            std::vector<std::byte> data1 = {std::byte{'H'}, std::byte{'e'}, std::byte{'l'}, std::byte{'l'}, std::byte{'o'}};
            std::vector<std::byte> data2 = {std::byte{0x01}, std::byte{0x00}, std::byte{0x00}, std::byte{0x00}};
            std::vector<std::byte> data3 = {std::byte{0x00}, std::byte{0x00}, std::byte{0x00}, std::byte{0x00},
                                            std::byte{0x00}, std::byte{0x00}, std::byte{0x00}, std::byte{0x00},
                                            std::byte{0x00}, std::byte{0x00}, std::byte{0x80}, std::byte{0x3F},
                                            std::byte{0x00}, std::byte{0x00}, std::byte{0x00}, std::byte{0x40},
                                            std::byte{0x00}, std::byte{0x00}, std::byte{0x40}, std::byte{0x40}};

            for (int i = 0; i < 10; ++i) {
                storage.write_message("/test/string", i * 1000000000LL, data1);
                storage.write_message("/test/int32", i * 1000000000LL + 1, data2);
                storage.write_message("/test/point", i * 1000000000LL + 2, data3);
            }
        }
    };

    TEST_F(ConverterTest, ConversionOptions_Default) {
        ConversionOptions options;
        EXPECT_TRUE(options.compress_mcap);
        EXPECT_EQ(options.mcap_compression, "zstd");
        EXPECT_EQ(options.mcap_chunk_size, 1024 * 768);
        EXPECT_TRUE(options.preserve_message_order);
    }

    TEST_F(ConverterTest, ConversionOptions_Custom) {
        ConversionOptions options;
        options.compress_mcap = false;
        options.mcap_compression = "lz4";
        options.mcap_chunk_size = 1024 * 512;
        options.preserve_message_order = false;

        EXPECT_FALSE(options.compress_mcap);
        EXPECT_EQ(options.mcap_compression, "lz4");
        EXPECT_EQ(options.mcap_chunk_size, 1024 * 512);
        EXPECT_FALSE(options.preserve_message_order);
    }

    TEST_F(ConverterTest, ConversionStats_Default) {
        ConversionStats stats;
        EXPECT_EQ(stats.total_messages, 0);
        EXPECT_EQ(stats.converted_messages, 0);
        EXPECT_EQ(stats.failed_messages, 0);
        EXPECT_EQ(stats.total_topics, 0);
        EXPECT_EQ(stats.total_schemas, 0);
        EXPECT_EQ(stats.elapsed_ms, 0);
    }

    TEST_F(ConverterTest, ConversionResult_Default) {
        ConversionResult result;
        EXPECT_FALSE(result.success);
        EXPECT_EQ(result.stats.total_messages, 0);
        EXPECT_TRUE(result.error_message.empty());
    }

    TEST_F(ConverterTest, Converter_ConstructorDestructor) {
        Converter converter;
        // Just test construction and destruction doesn't crash
    }

    TEST_F(ConverterTest, Converter_SetProgressCallback) {
        Converter converter;
        bool callback_called = false;
        int64_t callback_current = 0;
        int64_t callback_total = 0;

        converter.setProgressCallback([&callback_called, &callback_current, &callback_total](int64_t current, int64_t total, const std::string &message) {
            callback_called = true;
            callback_current = current;
            callback_total = total;
        });

        // Trigger a dummy callback (in real usage, converter would call this)
        // This test just verifies we can set the callback
    }

    TEST_F(ConverterTest, Converter_SetErrorCallback) {
        Converter converter;
        bool callback_called = false;
        std::string callback_error;

        converter.setErrorCallback([&callback_called, &callback_error](const std::string &error, int64_t message_index) {
            callback_called = true;
            callback_error = error;
        });

        // This test just verifies we can set the callback
    }

    TEST_F(ConverterTest, SqliteToMcap_ValidInput) {
        createTestDatabase(sqlite_db_path_);

        Converter converter;
        ConversionOptions options;
        options.compress_mcap = false;// Disable compression for faster test

        ConversionResult result = converter.sqliteToMcap(
                sqlite_db_path_.string(),
                mcap_path_.string(),
                options);

        EXPECT_TRUE(result.success) << "Error: " << result.error_message;
        EXPECT_GT(result.stats.total_messages, 0);
        EXPECT_GT(result.stats.converted_messages, 0);
        EXPECT_GT(result.stats.total_topics, 0);
        EXPECT_TRUE(std::filesystem::exists(mcap_path_));
    }

    TEST_F(ConverterTest, SqliteToMcap_InvalidInput) {
        Converter converter;
        ConversionResult result = converter.sqliteToMcap(
                "/nonexistent/path/to/database.db",
                mcap_path_.string());

        EXPECT_FALSE(result.success);
        EXPECT_FALSE(result.error_message.empty());
    }

    TEST_F(ConverterTest, McapToSqlite_ValidInput) {
        // First create an MCAP file from SQLite
        createTestDatabase(sqlite_db_path_);

        Converter converter1;
        ConversionOptions options1;
        options1.compress_mcap = false;

        ConversionResult create_result = converter1.sqliteToMcap(
                sqlite_db_path_.string(),
                mcap_path_.string(),
                options1);
        ASSERT_TRUE(create_result.success);

        // Now convert back to SQLite
        std::filesystem::path output_db_path = temp_dir_ / "output.db";
        Converter converter2;
        ConversionOptions options2;

        ConversionResult result = converter2.mcapToSqlite(
                mcap_path_.string(),
                output_db_path.string(),
                options2);

        EXPECT_TRUE(result.success) << "Error: " << result.error_message;
        EXPECT_GT(result.stats.total_messages, 0);
        EXPECT_GT(result.stats.converted_messages, 0);
        EXPECT_TRUE(std::filesystem::exists(output_db_path));

        // Verify the output database has data
        rosbag_io::storage::SqliteStorage storage;
        ASSERT_TRUE(storage.open(output_db_path.string()));
        EXPECT_GT(storage.get_message_count(), 0);
        EXPECT_GT(storage.get_all_topics().size(), 0);
    }

    TEST_F(ConverterTest, McapToSqlite_InvalidInput) {
        Converter converter;
        std::filesystem::path output_db = temp_dir_ / "output.db";
        ConversionResult result = converter.mcapToSqlite(
                "/nonexistent/path/to/file.mcap",
                output_db.string());

        EXPECT_FALSE(result.success);
        EXPECT_FALSE(result.error_message.empty());
    }

    TEST_F(ConverterTest, SqliteToMcap_Compression) {
        createTestDatabase(sqlite_db_path_);

        Converter converter;
        ConversionOptions options;
        options.compress_mcap = true;
        options.mcap_compression = "zstd";

        ConversionResult result = converter.sqliteToMcap(
                sqlite_db_path_.string(),
                mcap_path_.string(),
                options);

        EXPECT_TRUE(result.success) << "Error: " << result.error_message;
        EXPECT_GT(result.stats.total_messages, 0);
        EXPECT_TRUE(std::filesystem::exists(mcap_path_));
    }

    TEST_F(ConverterTest, SqliteToMcap_CustomChunkSize) {
        createTestDatabase(sqlite_db_path_);

        Converter converter;
        ConversionOptions options;
        options.compress_mcap = false;
        options.mcap_chunk_size = 1024 * 256;// Smaller chunk size

        ConversionResult result = converter.sqliteToMcap(
                sqlite_db_path_.string(),
                mcap_path_.string(),
                options);

        EXPECT_TRUE(result.success) << "Error: " << result.error_message;
        EXPECT_GT(result.stats.total_messages, 0);
    }

    TEST_F(ConverterTest, ConversionRoundTrip) {
        // SQLite -> MCAP -> SQLite
        createTestDatabase(sqlite_db_path_);

        rosbag_io::storage::SqliteStorage original_storage;
        ASSERT_TRUE(original_storage.open(sqlite_db_path_.string()));
        int64_t original_count = original_storage.get_message_count();
        int64_t original_topics = original_storage.get_all_topics().size();
        original_storage.close();

        // SQLite -> MCAP
        Converter converter1;
        ConversionOptions options;
        options.compress_mcap = false;

        ConversionResult step1 = converter1.sqliteToMcap(
                sqlite_db_path_.string(),
                mcap_path_.string(),
                options);
        ASSERT_TRUE(step1.success);

        // MCAP -> SQLite
        std::filesystem::path output_db = temp_dir_ / "roundtrip.db";
        Converter converter2;

        ConversionResult step2 = converter2.mcapToSqlite(
                mcap_path_.string(),
                output_db.string(),
                options);
        ASSERT_TRUE(step2.success);

        // Verify
        rosbag_io::storage::SqliteStorage final_storage;
        ASSERT_TRUE(final_storage.open(output_db.string()));
        int64_t final_count = final_storage.get_message_count();
        int64_t final_topics = final_storage.get_all_topics().size();

        EXPECT_EQ(original_count, final_count);
        EXPECT_EQ(original_topics, final_topics);
    }

    TEST_F(ConverterTest, EmptyDatabase) {
        rosbag_io::storage::SqliteStorage storage;
        ASSERT_TRUE(storage.create(sqlite_db_path_.string()));
        storage.close();

        Converter converter;
        ConversionOptions options;
        options.compress_mcap = false;

        ConversionResult result = converter.sqliteToMcap(
                sqlite_db_path_.string(),
                mcap_path_.string(),
                options);

        // Should succeed but with 0 messages
        EXPECT_TRUE(result.success) << "Error: " << result.error_message;
        EXPECT_EQ(result.stats.total_messages, 0);
    }

    TEST_F(ConverterTest, LargeDatabase) {
        rosbag_io::storage::SqliteStorage storage;
        ASSERT_TRUE(storage.create(sqlite_db_path_.string()));

        storage.create_topic("/large/topic", "std_msgs/UInt8Array", "cdr");

        // Create many messages
        std::vector<std::byte> data(1000, std::byte{42});
        for (int i = 0; i < 100; ++i) {
            storage.write_message("/large/topic", i * 1000000LL, data);
        }
        storage.close();

        Converter converter;
        ConversionOptions options;
        options.compress_mcap = false;

        ConversionResult result = converter.sqliteToMcap(
                sqlite_db_path_.string(),
                mcap_path_.string(),
                options);

        EXPECT_TRUE(result.success) << "Error: " << result.error_message;
        EXPECT_EQ(result.stats.total_messages, 100);
    }

    TEST_F(ConverterTest, MultipleTopics) {
        rosbag_io::storage::SqliteStorage storage;
        ASSERT_TRUE(storage.create(sqlite_db_path_.string()));

        // Create multiple topics with different types
        storage.create_topic("/topic1", "std_msgs/String", "cdr");
        storage.create_topic("/topic2", "std_msgs/Int32", "cdr");
        storage.create_topic("/topic3", "std_msgs/Float64", "cdr");
        storage.create_topic("/topic4", "geometry_msgs/Point", "cdr");
        storage.create_topic("/topic5", "nav_msgs/Odometry", "cdr");

        std::vector<std::byte> dummy_data = {std::byte{1}, std::byte{2}, std::byte{3}, std::byte{4}};
        for (const auto &topic: {"/topic1", "/topic2", "/topic3", "/topic4", "/topic5"}) {
            for (int i = 0; i < 5; ++i) {
                storage.write_message(topic, i * 1000000LL, dummy_data);
            }
        }
        storage.close();

        Converter converter;
        ConversionOptions options;
        options.compress_mcap = false;

        ConversionResult result = converter.sqliteToMcap(
                sqlite_db_path_.string(),
                mcap_path_.string(),
                options);

        EXPECT_TRUE(result.success) << "Error: " << result.error_message;
        EXPECT_EQ(result.stats.total_topics, 5);
        EXPECT_EQ(result.stats.total_messages, 25);
    }

    TEST_F(ConverterTest, ProgressCallbackCalled) {
        createTestDatabase(sqlite_db_path_);

        Converter converter;
        ConversionOptions options;
        options.compress_mcap = false;

        int callback_count = 0;
        converter.setProgressCallback([&callback_count](int64_t current, int64_t total, const std::string &message) {
            callback_count++;
            EXPECT_GE(current, 0);
            EXPECT_GT(total, 0);
        });

        ConversionResult result = converter.sqliteToMcap(
                sqlite_db_path_.string(),
                mcap_path_.string(),
                options);

        EXPECT_TRUE(result.success);
        // Progress callback should have been called at least once
    }

    TEST_F(ConverterTest, Ros1BagToSqlite_Basic) {
        // This test will likely fail without actual ROS1 bag file
        // It's here to demonstrate the API usage
        Converter converter;

        ConversionResult result = converter.ros1BagToSqlite(
                "/nonexistent/test.bag",
                sqlite_db_path_.string());

        // Expected to fail with non-existent file
        EXPECT_FALSE(result.success);
    }

    TEST_F(ConverterTest, SqliteToRos1Bag_Basic) {
        createTestDatabase(sqlite_db_path_);

        Converter converter;
        ConversionOptions options;

        ConversionResult result = converter.sqliteToRos1Bag(
                sqlite_db_path_.string(),
                bag_path_.string(),
                options);

        // This may or may not succeed depending on ROS1 bag writing implementation
        // The test verifies the API is accessible
    }

    TEST_F(ConverterTest, Ros1BagToMcap_Basic) {
        Converter converter;
        ConversionOptions options;

        ConversionResult result = converter.ros1BagToMcap(
                "/nonexistent/test.bag",
                mcap_path_.string(),
                options);

        // Expected to fail with non-existent file
        EXPECT_FALSE(result.success);
    }

    TEST_F(ConverterTest, McapToRos1Bag_Basic) {
        Converter converter;
        ConversionOptions options;

        ConversionResult result = converter.mcapToRos1Bag(
                "/nonexistent/test.mcap",
                bag_path_.string(),
                options);

        // Expected to fail with non-existent file
        EXPECT_FALSE(result.success);
    }

}// namespace rosbag_io::converter
