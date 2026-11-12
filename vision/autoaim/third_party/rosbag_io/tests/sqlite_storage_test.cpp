/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/storage/sqlite_storage.hpp"
#include "rosbag_io/storage/sqlite_wrapper.hpp"
#include <filesystem>
#include <gtest/gtest.h>
#include <vector>

namespace rosbag_io::storage {

    class SqliteStorageTest : public ::testing::Test {
    protected:
        void SetUp() override {
            test_db_path_ = std::filesystem::temp_directory_path() / "test_storage.db";
            std::filesystem::remove(test_db_path_);
        }

        void TearDown() override {
            std::filesystem::remove(test_db_path_);
        }

        std::filesystem::path test_db_path_;
    };

    TEST_F(SqliteStorageTest, CreateDatabase) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));
        EXPECT_TRUE(storage.is_open());
    }

    TEST_F(SqliteStorageTest, OpenFailurePropagatesToCaller) {
        SqliteStorage storage;
        EXPECT_THROW(storage.open(test_db_path_.string()), std::runtime_error);
    }

    TEST_F(SqliteStorageTest, ClosedStorageFailurePropagatesToCaller) {
        SqliteStorage storage;
        EXPECT_THROW(storage.get_all_topics(), std::logic_error);
        EXPECT_THROW(storage.create_topic("/topic", "std_msgs/msg/String"),
                     std::logic_error);
    }

    TEST_F(SqliteStorageTest, OpenReadOnlyDatabase) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));
        storage.close();

        ASSERT_TRUE(storage.open(test_db_path_.string(), SqliteStorage::OpenMode::ReadOnly));
        EXPECT_TRUE(storage.is_open());
    }

    TEST_F(SqliteStorageTest, OpenReadWriteDatabase) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));
        storage.close();

        ASSERT_TRUE(storage.open(test_db_path_.string(), SqliteStorage::OpenMode::ReadWrite));
        EXPECT_TRUE(storage.is_open());
    }

    TEST_F(SqliteStorageTest, OpenAppendDatabase) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));
        storage.close();

        ASSERT_TRUE(storage.open(test_db_path_.string(), SqliteStorage::OpenMode::Append));
        EXPECT_TRUE(storage.is_open());
    }

    TEST_F(SqliteStorageTest, CreateTopic) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic_id = storage.create_topic("/test_topic", "std_msgs/String", "cdr");
        EXPECT_GT(topic_id, 0);
    }

    TEST_F(SqliteStorageTest, CreateDuplicateTopic) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic_id1 = storage.create_topic("/test_topic", "std_msgs/String", "cdr");
        int64_t topic_id2 = storage.create_topic("/test_topic", "std_msgs/String", "cdr");

        EXPECT_EQ(topic_id1, topic_id2);
        EXPECT_GT(topic_id1, 0);
    }

    TEST_F(SqliteStorageTest, GetAllTopics) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        storage.create_topic("/topic1", "std_msgs/String", "cdr");
        storage.create_topic("/topic2", "std_msgs/Int32", "cdr");
        storage.create_topic("/topic3", "geometry_msgs/Point", "cdr");

        auto topics = storage.get_all_topics();
        EXPECT_EQ(topics.size(), 3);
        EXPECT_EQ(topics[0].name, "/topic1");
        EXPECT_EQ(topics[1].name, "/topic2");
        EXPECT_EQ(topics[2].name, "/topic3");
    }

    TEST_F(SqliteStorageTest, GetTopicIdByName) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic_id = storage.create_topic("/my_topic", "std_msgs/String", "cdr");
        int64_t found_id = storage.get_topic_id("/my_topic");

        EXPECT_EQ(topic_id, found_id);
    }

    TEST_F(SqliteStorageTest, GetTopicIdNotFound) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic_id = storage.get_topic_id("/nonexistent_topic");
        EXPECT_EQ(topic_id, -1);
    }

    TEST_F(SqliteStorageTest, WriteMessageByTopicId) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic_id = storage.create_topic("/test_topic", "std_msgs/String", "cdr");

        std::vector<std::byte> data = {std::byte{'H'}, std::byte{'e'}, std::byte{'l'}, std::byte{'l'}, std::byte{'o'}};
        int64_t msg_id = storage.write_message(topic_id, 1234567890, data);

        EXPECT_GT(msg_id, 0);
    }

    TEST_F(SqliteStorageTest, WriteEmptyMessageAsBlob) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));
        const int64_t topic_id =
                storage.create_topic("/empty", "example_msgs/msg/Empty", "cdr");

        ASSERT_GT(storage.write_message(topic_id, 1234, {}), 0);
        const auto messages = storage.get_messages_by_topic(topic_id);
        ASSERT_EQ(messages.size(), 1U);
        EXPECT_TRUE(messages.front().data.empty());
    }

    TEST_F(SqliteStorageTest, WriteMessageByTopicName) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        storage.create_topic("/test_topic", "std_msgs/String", "cdr");

        std::vector<std::byte> data = {std::byte{'W'}, std::byte{'o'}, std::byte{'r'}, std::byte{'l'}, std::byte{'d'}};
        int64_t msg_id = storage.write_message("/test_topic", 1234567890, data);

        EXPECT_GT(msg_id, 0);
    }

    TEST_F(SqliteStorageTest, WriteMessageToNonexistentTopic) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        std::vector<std::byte> data = {std::byte{'T'}, std::byte{'e'}, std::byte{'s'}, std::byte{'t'}};
        EXPECT_THROW(storage.write_message("/nonexistent_topic", 1234567890, data),
                     std::invalid_argument);
    }

    TEST_F(SqliteStorageTest, GetMessageCount) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic_id = storage.create_topic("/test_topic", "std_msgs/String", "cdr");

        EXPECT_EQ(storage.get_message_count(), 0);

        storage.write_message(topic_id, 1000, std::vector<std::byte>{std::byte{1}, std::byte{2}, std::byte{3}});
        storage.write_message(topic_id, 2000, std::vector<std::byte>{std::byte{4}, std::byte{5}, std::byte{6}});
        storage.write_message(topic_id, 3000, std::vector<std::byte>{std::byte{7}, std::byte{8}, std::byte{9}});

        EXPECT_EQ(storage.get_message_count(), 3);
    }

    TEST_F(SqliteStorageTest, GetMessageCountByTopic) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic1_id = storage.create_topic("/topic1", "std_msgs/String", "cdr");
        int64_t topic2_id = storage.create_topic("/topic2", "std_msgs/Int32", "cdr");

        storage.write_message(topic1_id, 1000, std::vector<std::byte>{std::byte{1}, std::byte{2}, std::byte{3}});
        storage.write_message(topic1_id, 2000, std::vector<std::byte>{std::byte{4}, std::byte{5}, std::byte{6}});
        storage.write_message(topic2_id, 3000, std::vector<std::byte>{std::byte{7}, std::byte{8}, std::byte{9}});

        EXPECT_EQ(storage.get_message_count(topic1_id), 2);
        EXPECT_EQ(storage.get_message_count(topic2_id), 1);
    }

    TEST_F(SqliteStorageTest, GetAllMessages) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic_id = storage.create_topic("/test_topic", "std_msgs/String", "cdr");

        storage.write_message(topic_id, 1000, std::vector<std::byte>{std::byte{1}, std::byte{2}, std::byte{3}});
        storage.write_message(topic_id, 2000, std::vector<std::byte>{std::byte{4}, std::byte{5}, std::byte{6}});

        auto messages = storage.get_all_messages();
        EXPECT_EQ(messages.size(), 2);
        EXPECT_EQ(messages[0].data.size(), 3);
        EXPECT_EQ(messages[1].data.size(), 3);
    }

    TEST_F(SqliteStorageTest, GetMessagesByTopicId) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic1_id = storage.create_topic("/topic1", "std_msgs/String", "cdr");
        int64_t topic2_id = storage.create_topic("/topic2", "std_msgs/Int32", "cdr");

        storage.write_message(topic1_id, 1000, std::vector<std::byte>{std::byte{1}, std::byte{2}, std::byte{3}});
        storage.write_message(topic2_id, 1500, std::vector<std::byte>{std::byte{4}, std::byte{5}, std::byte{6}});
        storage.write_message(topic1_id, 2000, std::vector<std::byte>{std::byte{7}, std::byte{8}, std::byte{9}});

        auto messages = storage.get_messages_by_topic(topic1_id);
        EXPECT_EQ(messages.size(), 2);
        EXPECT_EQ(messages[0].data, std::vector<std::byte>({std::byte{1}, std::byte{2}, std::byte{3}}));
        EXPECT_EQ(messages[1].data, std::vector<std::byte>({std::byte{7}, std::byte{8}, std::byte{9}}));
    }

    TEST_F(SqliteStorageTest, GetMessagesByTopicName) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        storage.create_topic("/topic1", "std_msgs/String", "cdr");
        storage.create_topic("/topic2", "std_msgs/Int32", "cdr");

        storage.write_message("/topic1", 1000, std::vector<std::byte>{std::byte{1}, std::byte{2}, std::byte{3}});
        storage.write_message("/topic2", 1500, std::vector<std::byte>{std::byte{4}, std::byte{5}, std::byte{6}});

        auto messages = storage.get_messages_by_topic("/topic1");
        EXPECT_EQ(messages.size(), 1);
        EXPECT_EQ(messages[0].data, std::vector<std::byte>({std::byte{1}, std::byte{2}, std::byte{3}}));
    }

    TEST_F(SqliteStorageTest, GetMessagesByTimeRange) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic_id = storage.create_topic("/test_topic", "std_msgs/String", "cdr");

        storage.write_message(topic_id, 1000, std::vector<std::byte>{std::byte{1}});
        storage.write_message(topic_id, 2000, std::vector<std::byte>{std::byte{2}});
        storage.write_message(topic_id, 3000, std::vector<std::byte>{std::byte{3}});
        storage.write_message(topic_id, 4000, std::vector<std::byte>{std::byte{4}});
        storage.write_message(topic_id, 5000, std::vector<std::byte>{std::byte{5}});

        auto messages = storage.get_messages_by_time_range(2000, 4000);
        EXPECT_EQ(messages.size(), 3);
        EXPECT_EQ(messages[0].timestamp, 2000);
        EXPECT_EQ(messages[1].timestamp, 3000);
        EXPECT_EQ(messages[2].timestamp, 4000);
    }

    TEST_F(SqliteStorageTest, ReadAllMessagesCallback) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic_id = storage.create_topic("/test_topic", "std_msgs/String", "cdr");

        storage.write_message(topic_id, 1000, std::vector<std::byte>{std::byte{1}, std::byte{2}});
        storage.write_message(topic_id, 2000, std::vector<std::byte>{std::byte{3}, std::byte{4}});

        int call_count = 0;
        storage.read_all_messages([&call_count](const MessageData &) {
            call_count++;
        });

        EXPECT_EQ(call_count, 2);
    }

    TEST_F(SqliteStorageTest, ReadMessagesByTopicCallback) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic1_id = storage.create_topic("/topic1", "std_msgs/String", "cdr");
        int64_t topic2_id = storage.create_topic("/topic2", "std_msgs/Int32", "cdr");

        storage.write_message(topic1_id, 1000, std::vector<std::byte>{std::byte{1}});
        storage.write_message(topic2_id, 2000, std::vector<std::byte>{std::byte{2}});
        storage.write_message(topic1_id, 3000, std::vector<std::byte>{std::byte{3}});

        int call_count = 0;
        storage.read_messages_by_topic("/topic1", [&call_count](const MessageData &) {
            call_count++;
        });

        EXPECT_EQ(call_count, 2);
    }

    TEST_F(SqliteStorageTest, CloseDatabase) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));
        EXPECT_TRUE(storage.is_open());

        storage.close();
        EXPECT_FALSE(storage.is_open());
    }

    TEST_F(SqliteStorageTest, ReopenDatabase) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        storage.create_topic("/test_topic", "std_msgs/String", "cdr");
        storage.write_message("/test_topic", 1000, std::vector<std::byte>{std::byte{1}, std::byte{2}, std::byte{3}});

        storage.close();

        ASSERT_TRUE(storage.open(test_db_path_.string()));
        EXPECT_EQ(storage.get_message_count(), 1);
        EXPECT_EQ(storage.get_all_topics().size(), 1);
    }

    TEST_F(SqliteStorageTest, EmptyDatabaseMessageCount) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        EXPECT_EQ(storage.get_message_count(), 0);
        EXPECT_EQ(storage.get_all_topics().size(), 0);
    }

    TEST_F(SqliteStorageTest, LargeMessageData) {
        SqliteStorage storage;
        ASSERT_TRUE(storage.create(test_db_path_.string()));

        int64_t topic_id = storage.create_topic("/large_topic", "std_msgs/String", "cdr");

        std::vector<std::byte> large_data(10000);
        for (size_t i = 0; i < large_data.size(); ++i) {
            large_data[i] = static_cast<std::byte>(i % 256);
        }

        int64_t msg_id = storage.write_message(topic_id, 1000, large_data);
        EXPECT_GT(msg_id, 0);

        auto messages = storage.get_all_messages();
        ASSERT_EQ(messages.size(), 1);
        EXPECT_EQ(messages[0].data.size(), 10000);
        EXPECT_EQ(messages[0].data[9999], std::byte{15});
    }

}// namespace rosbag_io::storage
