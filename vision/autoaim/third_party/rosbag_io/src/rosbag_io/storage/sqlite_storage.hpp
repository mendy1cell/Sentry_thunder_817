/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "rosbag_io/storage/sqlite_wrapper.hpp"

namespace rosbag_io::storage {

    using MessageCallback = std::function<void(const MessageData &)>;

    class SqliteStorage {
    public:
        enum class OpenMode {
            ReadOnly,
            ReadWrite,
            Append
        };

        SqliteStorage();
        ~SqliteStorage();

        // Open an existing database for reading
        bool open(const std::string &db_path, OpenMode mode = OpenMode::ReadOnly);

        // Create a new database
        bool create(const std::string &db_path);

        // Close the database
        void close();

        // Topic management
        int64_t create_topic(const std::string &name, const std::string &type,
                             const std::string &serialization_format = "cdr",
                             const std::string &type_hash = "",
                             const std::string &offered_qos_profiles = "");
        int64_t create_message_definition(const std::string &topic_type,
                                          const std::string &encoding,
                                          const std::string &definition,
                                          const std::string &type_hash = "");
        std::vector<TopicMetadata> get_all_topics() const;
        std::vector<MessageDefinition> get_all_message_definitions() const;
        int64_t get_topic_id(const std::string &name) const;

        // Message operations
        int64_t write_message(const std::string &topic_name, int64_t timestamp,
                              const std::vector<std::byte> &data);
        int64_t write_message(int64_t topic_id, int64_t timestamp,
                              const std::vector<std::byte> &data);

        // Read operations
        void read_all_messages(MessageCallback callback) const;
        void read_messages_by_topic(const std::string &topic_name, MessageCallback callback) const;
        void read_messages_by_topic(int64_t topic_id, MessageCallback callback) const;
        std::vector<MessageData> get_all_messages() const;
        std::vector<MessageData> get_messages_by_topic(const std::string &topic_name) const;
        std::vector<MessageData> get_messages_by_topic(int64_t topic_id) const;
        void seek(int64_t timestamp);
        std::optional<MessageData> read_next_message();
        std::optional<MessageData> read_first_message(int64_t topic_id) const;

        // Query by time range
        std::vector<MessageData> get_messages_by_time_range(int64_t start_time,
                                                            int64_t end_time) const;

        // Utility
        bool is_open() const { return db_wrapper_ != nullptr; }
        int64_t get_message_count() const;
        int64_t get_message_count(int64_t topic_id) const;
        std::optional<std::pair<int64_t, int64_t>> get_time_range() const;

    private:
        void reset_read_statement(int64_t timestamp);

        std::unique_ptr<SqliteWrapper> db_wrapper_;
        std::unordered_map<std::string, int64_t> topic_name_to_id_;
        sqlite3_stmt *read_statement_ = nullptr;
    };

}// namespace rosbag_io::storage
