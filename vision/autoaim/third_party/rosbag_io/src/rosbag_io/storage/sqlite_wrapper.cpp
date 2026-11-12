/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/storage/sqlite_wrapper.hpp"
#include <cstring>
#include <stdexcept>

namespace rosbag_io::storage {

    namespace {

        [[noreturn]] void throw_sqlite_error(sqlite3 *database,
                                             const std::string &operation) {
            throw std::runtime_error(operation + ": " + sqlite3_errmsg(database));
        }

    }// namespace

    // Callback for getting all topics
    // Supports backward compatibility with older database schemas
    static int topics_callback(void *data, int argc, char **argv, char **) {
        auto *topics = static_cast<std::vector<TopicMetadata> *>(data);
        if (argc >= 4) {
            TopicMetadata topic;
            // Core columns that exist in all versions
            if (argv[0]) topic.id = std::stoll(argv[0]);
            if (argv[1]) topic.name = argv[1];
            if (argv[2]) topic.type = argv[2];
            if (argv[3]) topic.serialization_format = argv[3];
            // Optional columns for newer schema versions
            if (argc >= 5 && argv[4]) {
                topic.offered_qos_profiles = argv[4];
            } else {
                topic.offered_qos_profiles = "";
            }
            if (argc >= 6 && argv[5]) {
                topic.type_description_hash = argv[5];
            } else {
                topic.type_description_hash = "";
            }
            topics->push_back(topic);
        }
        return 0;
    }

    // Callback for getting all message definitions
    static int message_definitions_callback(void *data, int argc, char **argv, char **) {
        auto *msg_defs = static_cast<std::vector<MessageDefinition> *>(data);
        if (argc >= 5) {
            MessageDefinition msg_def;
            if (argv[0]) msg_def.id = std::stoll(argv[0]);
            if (argv[1]) msg_def.topic_type = argv[1];
            if (argv[2]) msg_def.encoding = argv[2];
            if (argv[3]) msg_def.encoded_message_definition = argv[3];
            if (argv[4]) msg_def.type_description_hash = argv[4];
            msg_defs->push_back(msg_def);
        }
        return 0;
    }


    SqliteWrapper::SqliteWrapper(const std::string &db_path, bool read_only)
        : db_(nullptr), db_path_(db_path) {
        int flags = read_only ? SQLITE_OPEN_READONLY : (SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE);
        int rc = sqlite3_open_v2(db_path.c_str(), &db_, flags, nullptr);
        if (rc != SQLITE_OK) {
            const std::string message = db_ ? sqlite3_errmsg(db_)
                                            : sqlite3_errstr(rc);
            if (db_) {
                sqlite3_close(db_);
                db_ = nullptr;
            }
            throw std::runtime_error("failed to open SQLite database '" + db_path +
                                     "': " + message);
        }
    }

    SqliteWrapper::~SqliteWrapper() {
        if (db_) {
            sqlite3_close(db_);
        }
    }

    bool SqliteWrapper::table_exists(const std::string &table_name) {
        sqlite3_stmt *stmt;
        std::string sql = "SELECT count(*) FROM sqlite_master WHERE type = ? AND name = ?;";
        int result = 0;
        int rc = sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr);
        if (rc != SQLITE_OK) {
            throw_sqlite_error(db_, "failed to prepare table existence query");
        }
        sqlite3_bind_text(stmt, 1, "table", -1, SQLITE_STATIC);
        sqlite3_bind_text(stmt, 2, table_name.c_str(), -1, SQLITE_TRANSIENT);
        rc = sqlite3_step(stmt);
        if (rc == SQLITE_ROW) {
            result = sqlite3_column_int(stmt, 0);
        } else if (rc != SQLITE_DONE) {
            sqlite3_finalize(stmt);
            throw_sqlite_error(db_, "failed to query table existence");
        }
        sqlite3_finalize(stmt);
        return result > 0;
    }

    bool SqliteWrapper::column_exists(const std::string &table_name, const std::string &column_name) {
        sqlite3_stmt *stmt;
        std::string sql = "SELECT count(*) FROM pragma_table_info(?) WHERE name = ?;";
        int result = 0;
        int rc = sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr);
        if (rc != SQLITE_OK) {
            throw_sqlite_error(db_, "failed to prepare column existence query");
        }
        sqlite3_bind_text(stmt, 1, table_name.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(stmt, 2, column_name.c_str(), -1, SQLITE_TRANSIENT);
        rc = sqlite3_step(stmt);
        if (rc == SQLITE_ROW) {
            result = sqlite3_column_int(stmt, 0);
        } else if (rc != SQLITE_DONE) {
            sqlite3_finalize(stmt);
            throw_sqlite_error(db_, "failed to query column existence");
        }
        sqlite3_finalize(stmt);
        return result > 0;
    }

    void SqliteWrapper::migrate_database() {
        // Migrate older database schemas by adding missing columns
        // This provides backward compatibility for pre-foxy format databases

        if (!table_exists("topics")) {
            return;// No topics table to migrate
        }

        // Add offered_qos_profiles column if it doesn't exist (schema version 2+)
        if (!column_exists("topics", "offered_qos_profiles")) {
            execute("ALTER TABLE topics ADD COLUMN offered_qos_profiles TEXT NOT NULL DEFAULT '';");
        }

        // Add type_description_hash column if it doesn't exist (schema version 4+)
        if (!column_exists("topics", "type_description_hash")) {
            execute("ALTER TABLE topics ADD COLUMN type_description_hash TEXT NOT NULL DEFAULT '';");
        }
    }

    void SqliteWrapper::initialize_database() {
        // Create tables similar to rosbag2_storage_sqlite3 schema version 4
        execute("CREATE TABLE IF NOT EXISTS schema("
                "schema_version INTEGER PRIMARY KEY,"
                "ros_distro TEXT NOT NULL);");

        execute("CREATE TABLE IF NOT EXISTS topics("
                "id INTEGER PRIMARY KEY,"
                "name TEXT NOT NULL,"
                "type TEXT NOT NULL,"
                "serialization_format TEXT NOT NULL,"
                "offered_qos_profiles TEXT NOT NULL,"
                "type_description_hash TEXT NOT NULL);");

        execute("CREATE TABLE IF NOT EXISTS message_definitions("
                "id INTEGER PRIMARY KEY,"
                "topic_type TEXT NOT NULL,"
                "encoding TEXT NOT NULL,"
                "encoded_message_definition TEXT NOT NULL,"
                "type_description_hash TEXT NOT NULL);");

        execute("CREATE TABLE IF NOT EXISTS messages("
                "id INTEGER PRIMARY KEY,"
                "topic_id INTEGER NOT NULL,"
                "timestamp INTEGER NOT NULL,"
                "data BLOB NOT NULL);");

        execute("CREATE INDEX IF NOT EXISTS timestamp_idx ON messages (timestamp ASC);");

        // Insert schema version if not exists
        execute("INSERT OR IGNORE INTO schema (schema_version, ros_distro) "
                "VALUES (4, 'unknown');");
    }

    void SqliteWrapper::execute(const std::string &sql) {
        char *err_msg = nullptr;
        int rc = sqlite3_exec(db_, sql.c_str(), nullptr, nullptr, &err_msg);
        if (rc != SQLITE_OK) {
            const std::string message = err_msg ? err_msg : sqlite3_errmsg(db_);
            sqlite3_free(err_msg);
            throw std::runtime_error("SQLite execution failed: " + message);
        }
    }

    int64_t SqliteWrapper::insert_topic(const TopicMetadata &topic) {
        sqlite3_stmt *stmt;

        // Build INSERT statement dynamically based on available columns
        // This provides backward compatibility when writing to older database schemas
        std::string sql = "INSERT INTO topics (name, type, serialization_format";
        std::string values = "VALUES (?, ?, ?";

        int param_index = 4;// Start from 4 since we have 3 base parameters

        bool has_offered_qos_profiles = column_exists("topics", "offered_qos_profiles");
        bool has_type_description_hash = column_exists("topics", "type_description_hash");

        if (has_offered_qos_profiles) {
            sql += ", offered_qos_profiles";
            values += ", ?";
        }
        if (has_type_description_hash) {
            sql += ", type_description_hash";
            values += ", ?";
        }

        sql += ") " + values + ");";

        int rc = sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr);
        if (rc != SQLITE_OK) {
            throw_sqlite_error(db_, "failed to prepare topic insert");
        }

        // Bind base parameters
        sqlite3_bind_text(stmt, 1, topic.name.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(stmt, 2, topic.type.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(stmt, 3, topic.serialization_format.c_str(), -1, SQLITE_TRANSIENT);

        // Bind optional parameters if columns exist
        if (has_offered_qos_profiles) {
            sqlite3_bind_text(stmt, param_index++, topic.offered_qos_profiles.c_str(), -1, SQLITE_TRANSIENT);
        }
        if (has_type_description_hash) {
            sqlite3_bind_text(stmt, param_index, topic.type_description_hash.c_str(), -1, SQLITE_TRANSIENT);
        }

        rc = sqlite3_step(stmt);
        sqlite3_finalize(stmt);

        if (rc != SQLITE_DONE) {
            throw_sqlite_error(db_, "failed to insert topic");
        }

        return get_last_insert_id();
    }

    int64_t SqliteWrapper::insert_message_definition(
            const MessageDefinition &definition) {
        sqlite3_stmt *stmt = nullptr;
        constexpr const char *sql =
                "INSERT INTO message_definitions "
                "(topic_type, encoding, encoded_message_definition, type_description_hash) "
                "VALUES (?, ?, ?, ?);";
        if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) {
            throw_sqlite_error(db_, "failed to prepare message definition insert");
        }
        sqlite3_bind_text(stmt, 1, definition.topic_type.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(stmt, 2, definition.encoding.c_str(), -1, SQLITE_TRANSIENT);
        sqlite3_bind_text(stmt, 3, definition.encoded_message_definition.c_str(), -1,
                          SQLITE_TRANSIENT);
        sqlite3_bind_text(stmt, 4, definition.type_description_hash.c_str(), -1,
                          SQLITE_TRANSIENT);
        const int rc = sqlite3_step(stmt);
        sqlite3_finalize(stmt);
        if (rc != SQLITE_DONE) {
            throw_sqlite_error(db_, "failed to insert message definition");
        }
        return get_last_insert_id();
    }

    int64_t SqliteWrapper::insert_message(int64_t topic_id, int64_t timestamp,
                                          const std::vector<std::byte> &data) {
        sqlite3_stmt *stmt;
        std::string sql = "INSERT INTO messages (topic_id, timestamp, data) VALUES (?, ?, ?);";

        int rc = sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr);
        if (rc != SQLITE_OK) {
            throw_sqlite_error(db_, "failed to prepare message insert");
        }

        sqlite3_bind_int64(stmt, 1, topic_id);
        sqlite3_bind_int64(stmt, 2, timestamp);
        if (data.empty()) {
            // sqlite3_bind_blob() treats a null pointer as SQL NULL even when
            // the byte count is zero. rosbag2 requires messages.data to be a
            // non-null BLOB, so bind an explicit zero-length blob instead.
            sqlite3_bind_zeroblob(stmt, 3, 0);
        } else {
            sqlite3_bind_blob(stmt, 3, data.data(), static_cast<int>(data.size()),
                              SQLITE_TRANSIENT);
        }

        rc = sqlite3_step(stmt);
        sqlite3_finalize(stmt);

        if (rc != SQLITE_DONE) {
            throw_sqlite_error(db_, "failed to insert message");
        }

        return get_last_insert_id();
    }

    std::vector<MessageDefinition> SqliteWrapper::get_all_message_definitions() {
        std::vector<MessageDefinition> msg_definitions;

        // Check if message_definitions table exists
        if (!table_exists("message_definitions")) {
            return msg_definitions;
        }

        std::string sql = "SELECT id, topic_type, encoding, encoded_message_definition, type_description_hash "
                          "FROM message_definitions ORDER BY id;";

        char *err_msg = nullptr;
        int rc = sqlite3_exec(db_, sql.c_str(), message_definitions_callback, &msg_definitions, &err_msg);
        if (rc != SQLITE_OK) {
            const std::string message = err_msg ? err_msg : sqlite3_errmsg(db_);
            sqlite3_free(err_msg);
            throw std::runtime_error("failed to read message definitions: " + message);
        }
        return msg_definitions;
    }

    std::vector<TopicMetadata> SqliteWrapper::get_all_topics() {
        std::vector<TopicMetadata> topics;

        // Build SQL query dynamically based on available columns
        // This provides backward compatibility with older database schemas
        std::string sql = "SELECT id, name, type, serialization_format";

        // Check for optional columns
        bool has_offered_qos_profiles = column_exists("topics", "offered_qos_profiles");
        bool has_type_description_hash = column_exists("topics", "type_description_hash");

        if (has_offered_qos_profiles) {
            sql += ", offered_qos_profiles";
        }
        if (has_type_description_hash) {
            sql += ", type_description_hash";
        }

        sql += " FROM topics ORDER BY id;";

        char *err_msg = nullptr;
        int rc = sqlite3_exec(db_, sql.c_str(), topics_callback, &topics, &err_msg);
        if (rc != SQLITE_OK) {
            const std::string message = err_msg ? err_msg : sqlite3_errmsg(db_);
            sqlite3_free(err_msg);
            throw std::runtime_error("failed to read topics: " + message);
        }
        return topics;
    }

    std::vector<MessageData> SqliteWrapper::read_messages(int64_t topic_id) {
        std::vector<MessageData> messages;

        std::string sql = "SELECT id, topic_id, timestamp, data FROM messages";
        if (topic_id >= 0) {
            sql += " WHERE topic_id = ?";
        }
        sql += " ORDER BY timestamp ASC;";

        sqlite3_stmt *stmt;
        int rc = sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr);
        if (rc != SQLITE_OK) {
            throw_sqlite_error(db_, "failed to prepare message query");
        }

        if (topic_id >= 0) {
            sqlite3_bind_int64(stmt, 1, topic_id);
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

            messages.push_back(msg);
        }

        sqlite3_finalize(stmt);
        if (rc != SQLITE_DONE) {
            throw_sqlite_error(db_, "failed to read messages");
        }
        return messages;
    }

    MessageData SqliteWrapper::read_message_by_id(int64_t message_id) {
        MessageData msg;
        msg.id = -1;

        std::string sql = "SELECT id, topic_id, timestamp, data FROM messages WHERE id = ?;";
        sqlite3_stmt *stmt;
        int rc = sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr);
        if (rc != SQLITE_OK) {
            throw_sqlite_error(db_, "failed to prepare message-by-id query");
        }

        sqlite3_bind_int64(stmt, 1, message_id);

        rc = sqlite3_step(stmt);
        if (rc == SQLITE_ROW) {
            msg.id = sqlite3_column_int64(stmt, 0);
            msg.topic_id = sqlite3_column_int64(stmt, 1);
            msg.timestamp = sqlite3_column_int64(stmt, 2);

            const void *blob = sqlite3_column_blob(stmt, 3);
            int blob_size = sqlite3_column_bytes(stmt, 3);
            if (blob && blob_size > 0) {
                msg.data.resize(blob_size);
                std::memcpy(msg.data.data(), blob, blob_size);
            }
        } else if (rc != SQLITE_DONE) {
            sqlite3_finalize(stmt);
            throw_sqlite_error(db_, "failed to read message by id");
        }

        sqlite3_finalize(stmt);
        return msg;
    }

    int64_t SqliteWrapper::get_last_insert_id() {
        return sqlite3_last_insert_rowid(db_);
    }

    sqlite3 *SqliteWrapper::get_database() {
        return db_;
    }

}// namespace rosbag_io::storage
