/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/storage/sqlite_storage.hpp"
#include <cstring>
#include <limits>
#include <stdexcept>
#include <unordered_map>

namespace rosbag_io::storage {

    // Callback for counting messages
    static int count_callback(void *data, int argc, char **argv, char **) {
        int64_t *count = static_cast<int64_t *>(data);
        if (argc > 0 && argv[0]) {
            *count = std::stoll(argv[0]);
        }
        return 0;
    }

    SqliteStorage::SqliteStorage() : db_wrapper_(nullptr) {}

    SqliteStorage::~SqliteStorage() {
        close();
    }

    bool SqliteStorage::open(const std::string &db_path, OpenMode mode) {
        const bool read_only = mode == OpenMode::ReadOnly;
        db_wrapper_ = std::make_unique<SqliteWrapper>(db_path, read_only);
        if (!db_wrapper_->table_exists("topics") ||
            !db_wrapper_->table_exists("messages")) {
            close();
            throw std::runtime_error(
                    "SQLite rosbag does not contain topics and messages tables: " +
                    db_path);
        }
        if (!read_only) {
            db_wrapper_->migrate_database();
        }
        for (const auto &topic: db_wrapper_->get_all_topics()) {
            topic_name_to_id_[topic.name] = topic.id;
        }
        return true;
    }

    bool SqliteStorage::create(const std::string &db_path) {
        db_wrapper_ = std::make_unique<SqliteWrapper>(db_path, false);
        db_wrapper_->initialize_database();
        return true;
    }

    void SqliteStorage::close() {
        if (read_statement_) {
            sqlite3_finalize(read_statement_);
            read_statement_ = nullptr;
        }
        db_wrapper_.reset();
        topic_name_to_id_.clear();
    }

    int64_t SqliteStorage::create_topic(const std::string &name, const std::string &type,
                                        const std::string &serialization_format,
                                        const std::string &type_hash,
                                        const std::string &offered_qos_profiles) {
        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }

        // Check if topic already exists
        if (topic_name_to_id_.find(name) != topic_name_to_id_.end()) {
            return topic_name_to_id_[name];
        }

        TopicMetadata topic;
        topic.name = name;
        topic.type = type;
        topic.serialization_format = serialization_format;
        topic.offered_qos_profiles = offered_qos_profiles;
        topic.type_description_hash = type_hash;

        int64_t topic_id = db_wrapper_->insert_topic(topic);
        if (topic_id > 0) {
            topic_name_to_id_[name] = topic_id;
        }

        return topic_id;
    }

    int64_t SqliteStorage::create_message_definition(
            const std::string &topic_type,
            const std::string &encoding,
            const std::string &definition,
            const std::string &type_hash) {
        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }
        return db_wrapper_->insert_message_definition(
                {.id = 0,
                 .topic_type = topic_type,
                 .encoding = encoding,
                 .encoded_message_definition = definition,
                 .type_description_hash = type_hash});
    }

    std::vector<TopicMetadata> SqliteStorage::get_all_topics() const {
        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }
        return db_wrapper_->get_all_topics();
    }

    std::vector<MessageDefinition> SqliteStorage::get_all_message_definitions() const {
        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }
        return db_wrapper_->get_all_message_definitions();
    }

    int64_t SqliteStorage::get_topic_id(const std::string &name) const {
        auto it = topic_name_to_id_.find(name);
        if (it != topic_name_to_id_.end()) {
            return it->second;
        }

        // Try to query from database using prepared statement
        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }

        sqlite3_stmt *stmt;
        std::string sql = "SELECT id FROM topics WHERE name = ?;";
        int64_t topic_id = -1;
        int rc = sqlite3_prepare_v2(db_wrapper_->get_database(), sql.c_str(), -1, &stmt, nullptr);
        if (rc == SQLITE_OK) {
            sqlite3_bind_text(stmt, 1, name.c_str(), -1, SQLITE_TRANSIENT);
            if (sqlite3_step(stmt) == SQLITE_ROW) {
                topic_id = sqlite3_column_int64(stmt, 0);
            }
            sqlite3_finalize(stmt);
        }
        return topic_id;
    }

    int64_t SqliteStorage::write_message(const std::string &topic_name, int64_t timestamp,
                                         const std::vector<std::byte> &data) {
        int64_t topic_id = get_topic_id(topic_name);
        if (topic_id < 0) {
            throw std::invalid_argument("SQLite topic not found: " + topic_name);
        }
        return write_message(topic_id, timestamp, data);
    }

    int64_t SqliteStorage::write_message(int64_t topic_id, int64_t timestamp,
                                         const std::vector<std::byte> &data) {
        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }
        return db_wrapper_->insert_message(topic_id, timestamp, data);
    }

    void SqliteStorage::read_all_messages(MessageCallback callback) const {
        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }

        std::string sql = "SELECT id, topic_id, timestamp, data FROM messages ORDER BY timestamp ASC;";
        sqlite3_stmt *stmt;
        int rc = sqlite3_prepare_v2(db_wrapper_->get_database(), sql.c_str(), -1, &stmt, nullptr);
        if (rc != SQLITE_OK) {
            throw std::runtime_error(
                    "failed to prepare SQLite message query: " +
                    std::string(sqlite3_errmsg(db_wrapper_->get_database())));
        }

        while ((rc = sqlite3_step(stmt)) == SQLITE_ROW) {
            MessageData msg;
            msg.id = sqlite3_column_int64(stmt, 0);
            msg.topic_id = sqlite3_column_int64(stmt, 1);
            msg.timestamp = sqlite3_column_int64(stmt, 2);

            const void *blob = sqlite3_column_blob(stmt, 3);
            int blob_size = sqlite3_column_bytes(stmt, 3);
            if (blob && blob_size > 0) {
                msg.data.resize(blob_size);
                std::memcpy(msg.data.data(), blob, blob_size);
            }

            callback(msg);
        }

        sqlite3_finalize(stmt);
        if (rc != SQLITE_DONE) {
            throw std::runtime_error(
                    "failed to read SQLite messages: " +
                    std::string(sqlite3_errmsg(db_wrapper_->get_database())));
        }
    }

    void SqliteStorage::read_messages_by_topic(const std::string &topic_name,
                                               MessageCallback callback) const {
        int64_t topic_id = get_topic_id(topic_name);
        if (topic_id < 0) {
            throw std::invalid_argument("SQLite topic not found: " + topic_name);
        }
        read_messages_by_topic(topic_id, callback);
    }

    void SqliteStorage::read_messages_by_topic(int64_t topic_id, MessageCallback callback) const {
        if (!db_wrapper_ || topic_id < 0) {
            throw std::logic_error("SQLite database is not open or topic ID is invalid");
        }
        auto messages = db_wrapper_->read_messages(topic_id);
        for (const auto &msg: messages) {
            callback(msg);
        }
    }

    std::vector<MessageData> SqliteStorage::get_all_messages() const {
        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }
        return db_wrapper_->read_messages(-1);
    }

    std::vector<MessageData> SqliteStorage::get_messages_by_topic(const std::string &topic_name) const {
        int64_t topic_id = get_topic_id(topic_name);
        if (topic_id < 0) {
            throw std::invalid_argument("SQLite topic not found: " + topic_name);
        }
        return get_messages_by_topic(topic_id);
    }

    std::vector<MessageData> SqliteStorage::get_messages_by_topic(int64_t topic_id) const {
        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }
        return db_wrapper_->read_messages(topic_id);
    }

    void SqliteStorage::reset_read_statement(int64_t timestamp) {
        if (!db_wrapper_) {
            throw std::runtime_error("database not open");
        }
        if (read_statement_) {
            sqlite3_finalize(read_statement_);
            read_statement_ = nullptr;
        }
        constexpr const char *sql =
                "SELECT id, topic_id, timestamp, data FROM messages "
                "WHERE timestamp >= ? ORDER BY timestamp ASC, id ASC;";
        if (sqlite3_prepare_v2(db_wrapper_->get_database(), sql, -1,
                               &read_statement_, nullptr) != SQLITE_OK) {
            throw std::runtime_error("failed to prepare SQLite message cursor");
        }
        sqlite3_bind_int64(read_statement_, 1, timestamp);
    }

    void SqliteStorage::seek(int64_t timestamp) {
        reset_read_statement(timestamp);
    }

    std::optional<MessageData> SqliteStorage::read_next_message() {
        if (!read_statement_) {
            reset_read_statement(std::numeric_limits<int64_t>::min());
        }
        const int rc = sqlite3_step(read_statement_);
        if (rc == SQLITE_DONE) {
            return std::nullopt;
        }
        if (rc != SQLITE_ROW) {
            throw std::runtime_error("failed to read next SQLite message");
        }
        MessageData message;
        message.id = sqlite3_column_int64(read_statement_, 0);
        message.topic_id = sqlite3_column_int64(read_statement_, 1);
        message.timestamp = sqlite3_column_int64(read_statement_, 2);
        const void *blob = sqlite3_column_blob(read_statement_, 3);
        const int blob_size = sqlite3_column_bytes(read_statement_, 3);
        if (blob && blob_size > 0) {
            message.data.resize(static_cast<size_t>(blob_size));
            std::memcpy(message.data.data(), blob, static_cast<size_t>(blob_size));
        }
        return message;
    }

    std::optional<MessageData> SqliteStorage::read_first_message(
            int64_t topic_id) const {
        if (!db_wrapper_ || topic_id < 0) {
            throw std::logic_error(
                    "SQLite database is not open or topic ID is invalid");
        }
        sqlite3_stmt *statement = nullptr;
        constexpr const char *sql =
                "SELECT id, topic_id, timestamp, data FROM messages "
                "WHERE topic_id = ? ORDER BY timestamp ASC, id ASC LIMIT 1;";
        if (sqlite3_prepare_v2(db_wrapper_->get_database(), sql, -1, &statement,
                               nullptr) != SQLITE_OK) {
            throw std::runtime_error("failed to prepare SQLite first-message query");
        }
        sqlite3_bind_int64(statement, 1, topic_id);
        const int result = sqlite3_step(statement);
        if (result == SQLITE_DONE) {
            sqlite3_finalize(statement);
            return std::nullopt;
        }
        if (result != SQLITE_ROW) {
            sqlite3_finalize(statement);
            throw std::runtime_error("failed to read first SQLite message");
        }
        MessageData message;
        message.id = sqlite3_column_int64(statement, 0);
        message.topic_id = sqlite3_column_int64(statement, 1);
        message.timestamp = sqlite3_column_int64(statement, 2);
        const void *blob = sqlite3_column_blob(statement, 3);
        const int blob_size = sqlite3_column_bytes(statement, 3);
        if (blob && blob_size > 0) {
            message.data.resize(static_cast<size_t>(blob_size));
            std::memcpy(message.data.data(), blob, static_cast<size_t>(blob_size));
        }
        sqlite3_finalize(statement);
        return message;
    }

    std::vector<MessageData> SqliteStorage::get_messages_by_time_range(int64_t start_time,
                                                                       int64_t end_time) const {
        std::vector<MessageData> messages;

        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }

        std::string sql = "SELECT id, topic_id, timestamp, data FROM messages "
                          "WHERE timestamp >= ? AND timestamp <= ? ORDER BY timestamp ASC;";

        sqlite3_stmt *stmt;
        int rc = sqlite3_prepare_v2(db_wrapper_->get_database(), sql.c_str(), -1, &stmt, nullptr);
        if (rc != SQLITE_OK) {
            throw std::runtime_error(
                    "failed to prepare SQLite time-range query: " +
                    std::string(sqlite3_errmsg(db_wrapper_->get_database())));
        }

        sqlite3_bind_int64(stmt, 1, start_time);
        sqlite3_bind_int64(stmt, 2, end_time);

        while ((rc = sqlite3_step(stmt)) == SQLITE_ROW) {
            MessageData msg;
            msg.id = sqlite3_column_int64(stmt, 0);
            msg.topic_id = sqlite3_column_int64(stmt, 1);
            msg.timestamp = sqlite3_column_int64(stmt, 2);

            const void *blob = sqlite3_column_blob(stmt, 3);
            int blob_size = sqlite3_column_bytes(stmt, 3);
            if (blob && blob_size > 0) {
                msg.data.resize(blob_size);
                std::memcpy(msg.data.data(), blob, blob_size);
            }

            messages.push_back(msg);
        }

        sqlite3_finalize(stmt);
        if (rc != SQLITE_DONE) {
            throw std::runtime_error(
                    "failed to read SQLite time range: " +
                    std::string(sqlite3_errmsg(db_wrapper_->get_database())));
        }
        return messages;
    }

    int64_t SqliteStorage::get_message_count() const {
        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }

        std::string sql = "SELECT count(*) FROM messages;";
        int64_t count = 0;
        char *err_msg = nullptr;
        const int rc = sqlite3_exec(db_wrapper_->get_database(), sql.c_str(),
                                    count_callback, &count, &err_msg);
        if (rc != SQLITE_OK) {
            const std::string message = err_msg
                                                ? err_msg
                                                : sqlite3_errmsg(
                                                          db_wrapper_->get_database());
            sqlite3_free(err_msg);
            throw std::runtime_error("failed to count SQLite messages: " + message);
        }
        return count;
    }

    int64_t SqliteStorage::get_message_count(int64_t topic_id) const {
        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }

        sqlite3_stmt *stmt;
        std::string sql = "SELECT count(*) FROM messages WHERE topic_id = ?;";
        int64_t count = 0;
        int rc = sqlite3_prepare_v2(db_wrapper_->get_database(), sql.c_str(), -1, &stmt, nullptr);
        if (rc != SQLITE_OK) {
            throw std::runtime_error(
                    "failed to prepare SQLite count query: " +
                    std::string(sqlite3_errmsg(db_wrapper_->get_database())));
        }
        sqlite3_bind_int64(stmt, 1, topic_id);
        rc = sqlite3_step(stmt);
        if (rc == SQLITE_ROW) {
            count = sqlite3_column_int64(stmt, 0);
        } else {
            sqlite3_finalize(stmt);
            throw std::runtime_error(
                    "failed to count SQLite topic messages: " +
                    std::string(sqlite3_errmsg(db_wrapper_->get_database())));
        }
        sqlite3_finalize(stmt);
        return count;
    }

    std::optional<std::pair<int64_t, int64_t>> SqliteStorage::get_time_range() const {
        if (!db_wrapper_) {
            throw std::logic_error("SQLite database is not open");
        }
        sqlite3_stmt *statement = nullptr;
        constexpr const char *sql = "SELECT MIN(timestamp), MAX(timestamp) FROM messages;";
        if (sqlite3_prepare_v2(db_wrapper_->get_database(), sql, -1, &statement,
                               nullptr) != SQLITE_OK) {
            throw std::runtime_error(
                    "failed to prepare SQLite time-range query: " +
                    std::string(sqlite3_errmsg(db_wrapper_->get_database())));
        }
        std::optional<std::pair<int64_t, int64_t>> result;
        const int rc = sqlite3_step(statement);
        if (rc == SQLITE_ROW && sqlite3_column_type(statement, 0) != SQLITE_NULL) {
            result = std::pair{sqlite3_column_int64(statement, 0),
                               sqlite3_column_int64(statement, 1)};
        } else if (rc != SQLITE_ROW && rc != SQLITE_DONE) {
            sqlite3_finalize(statement);
            throw std::runtime_error(
                    "failed to read SQLite time range: " +
                    std::string(sqlite3_errmsg(db_wrapper_->get_database())));
        }
        sqlite3_finalize(statement);
        return result;
    }

}// namespace rosbag_io::storage
