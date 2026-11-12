/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <cstdint>
#include <sqlite3.h>
#include <string>
#include <vector>

namespace rosbag_io::storage {

    struct MessageDefinition {
        int64_t id;
        std::string topic_type;
        std::string encoding;
        std::string encoded_message_definition;
        std::string type_description_hash;
    };

    struct TopicMetadata {
        int64_t id;
        std::string name;
        std::string type;
        std::string serialization_format;
        std::string offered_qos_profiles;
        std::string type_description_hash;
    };

    struct MessageData {
        int64_t id;
        int64_t timestamp;
        int64_t topic_id;
        std::vector<std::byte> data;
    };

    class SqliteWrapper {
    public:
        SqliteWrapper(const std::string &db_path, bool read_only = false);
        ~SqliteWrapper();

        // Query functions
        bool table_exists(const std::string &table_name);
        bool column_exists(const std::string &table_name, const std::string &column_name);
        std::vector<TopicMetadata> get_all_topics();
        std::vector<MessageDefinition> get_all_message_definitions();

        // Migration
        void migrate_database();
        std::vector<MessageData> read_messages(int64_t topic_id = -1);
        MessageData read_message_by_id(int64_t message_id);

        // Write functions
        void initialize_database();
        int64_t insert_topic(const TopicMetadata &topic);
        int64_t insert_message_definition(const MessageDefinition &definition);
        int64_t insert_message(int64_t topic_id, int64_t timestamp, const std::vector<std::byte> &data);

        // Utility
        int64_t get_last_insert_id();
        sqlite3 *get_database();
        void execute(const std::string &sql);

    private:
        sqlite3 *db_;
        std::string db_path_;
    };

}// namespace rosbag_io::storage
