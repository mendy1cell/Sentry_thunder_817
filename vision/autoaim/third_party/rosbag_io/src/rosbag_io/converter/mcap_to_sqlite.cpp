/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/converter/mcap_to_sqlite.hpp"
#include <chrono>
#include <sqlite3.h>
#include <sstream>
#include <unordered_map>

namespace rosbag_io::converter {

    // ============================================================================
    // Constants
    // ============================================================================

    constexpr int kRosbag2SchemaVersion = 4;
    constexpr int kRosbag2MetadataVersion = 5;
    constexpr int kRosbag2MetadataYamlVersion = 8;
    constexpr char kRosDistro[] = "humble";
    constexpr int kProgressReportInterval = 1000;

    // SQLite table creation statements
    constexpr char kCreateSchemaTable[] =
            "CREATE TABLE schema("
            "schema_version INTEGER PRIMARY KEY,"
            "ros_distro TEXT NOT NULL);";

    constexpr char kCreateMetadataTable[] =
            "CREATE TABLE metadata("
            "id INTEGER PRIMARY KEY,"
            "metadata_version INTEGER NOT NULL,"
            "metadata TEXT NOT NULL);";

    constexpr char kCreateTopicsTable[] =
            "CREATE TABLE topics("
            "id INTEGER PRIMARY KEY,"
            "name TEXT NOT NULL,"
            "type TEXT NOT NULL,"
            "serialization_format TEXT NOT NULL,"
            "offered_qos_profiles TEXT NOT NULL,"
            "type_description_hash TEXT NOT NULL);";

    constexpr char kCreateMessageDefinitionsTable[] =
            "CREATE TABLE message_definitions("
            "id INTEGER PRIMARY KEY,"
            "topic_type TEXT NOT NULL,"
            "encoding TEXT NOT NULL,"
            "encoded_message_definition TEXT NOT NULL,"
            "type_description_hash TEXT NOT NULL);";

    constexpr char kCreateMessagesTable[] =
            "CREATE TABLE messages("
            "id INTEGER PRIMARY KEY,"
            "topic_id INTEGER NOT NULL,"
            "timestamp INTEGER NOT NULL,"
            "data BLOB NOT NULL);";

    constexpr char kCreateTimestampIndex[] =
            "CREATE INDEX timestamp_idx ON messages (timestamp ASC);";

    // SQLite PRAGMA statements for performance optimization
    constexpr char kPragmaJournalMode[] = "PRAGMA journal_mode=MEMORY;";
    constexpr char kPragmaLockingMode[] = "PRAGMA locking_mode=EXCLUSIVE;";
    constexpr char kPragmaSynchronous[] = "PRAGMA synchronous=OFF;";
    constexpr char kPragmaTempStore[] = "PRAGMA temp_store=MEMORY;";
    constexpr char kPragmaCacheSize[] = "PRAGMA cache_size=-64000;";// 64MB cache

    // ============================================================================
    // RAII Helper Classes
    // ============================================================================

    // RAII guard for sqlite3* resource management
    class SqliteDbGuard {
    public:
        explicit SqliteDbGuard(sqlite3 *db = nullptr) : db_(db) {}
        ~SqliteDbGuard() {
            if (db_) sqlite3_close(db_);
        }

        SqliteDbGuard(const SqliteDbGuard &) = delete;
        SqliteDbGuard &operator=(const SqliteDbGuard &) = delete;

        SqliteDbGuard(SqliteDbGuard &&other) noexcept : db_(other.db_) { other.db_ = nullptr; }
        SqliteDbGuard &operator=(SqliteDbGuard &&other) noexcept {
            if (this != &other) {
                if (db_) sqlite3_close(db_);
                db_ = other.db_;
                other.db_ = nullptr;
            }
            return *this;
        }

        [[nodiscard]] sqlite3 *get() const { return db_; }
        sqlite3 *release() {
            auto *p = db_;
            db_ = nullptr;
            return p;
        }
        void reset(sqlite3 *db = nullptr) {
            if (db_) sqlite3_close(db_);
            db_ = db;
        }

    private:
        sqlite3 *db_;
    };

    // RAII guard for sqlite3_stmt* resource management
    class StmtGuard {
    public:
        explicit StmtGuard(sqlite3_stmt *stmt = nullptr) : stmt_(stmt) {}
        ~StmtGuard() {
            if (stmt_) sqlite3_finalize(stmt_);
        }

        StmtGuard(const StmtGuard &) = delete;
        StmtGuard &operator=(const StmtGuard &) = delete;

        StmtGuard(StmtGuard &&other) noexcept : stmt_(other.stmt_) { other.stmt_ = nullptr; }
        StmtGuard &operator=(StmtGuard &&other) noexcept {
            if (this != &other) {
                if (stmt_) sqlite3_finalize(stmt_);
                stmt_ = other.stmt_;
                other.stmt_ = nullptr;
            }
            return *this;
        }

        [[nodiscard]] sqlite3_stmt *get() const { return stmt_; }
        void reset(sqlite3_stmt *stmt = nullptr) {
            if (stmt_) sqlite3_finalize(stmt_);
            stmt_ = stmt;
        }

    private:
        sqlite3_stmt *stmt_;
    };

    // RAII guard for SQLite transaction management
    class TransactionGuard {
    public:
        explicit TransactionGuard(sqlite3 *db) : db_(db), committed_(false) {}
        ~TransactionGuard() {
            if (!committed_) {
                char *errmsg = nullptr;
                sqlite3_exec(db_, "ROLLBACK;", nullptr, nullptr, &errmsg);
                if (errmsg) sqlite3_free(errmsg);
            }
        }

        void commit() { committed_ = true; }

    private:
        sqlite3 *db_;
        bool committed_;
    };

    // ============================================================================
    // Helper Functions
    // ============================================================================

    // Execute SQL statement with error handling
    bool ExecSql(sqlite3 *db, const char *sql, std::string &error_msg) {
        char *errmsg = nullptr;
        int rc = sqlite3_exec(db, sql, nullptr, nullptr, &errmsg);
        if (rc != SQLITE_OK && errmsg) {
            error_msg = errmsg;
            sqlite3_free(errmsg);
            return false;
        }
        return true;
    }

    // Extract filename from path
    static std::string ExtractFilename(const std::string &path) {
        const size_t pos = path.find_last_of("/\\");
        return (pos == std::string::npos) ? path : path.substr(pos + 1);
    }

    // ============================================================================
    // McapToSqliteConverter Private Methods
    // ============================================================================

    std::string McapToSqliteConverter::generateMetadataYaml(
            const std::string &filename,
            int64_t start_time,
            int64_t end_time,
            uint64_t msg_count,
            const std::vector<ChannelInfo> &channels,
            const std::optional<mcap::Statistics> &mcap_stats) {

        std::ostringstream yaml;
        const int64_t duration_ns = end_time - start_time;

        // Header fields
        yaml << "compression_format: ''\n";
        yaml << "compression_mode: ''\n";
        yaml << "custom_data: null\n";
        yaml << "duration:\n";
        yaml << "  nanoseconds: " << duration_ns << "\n";

        // File info
        yaml << "files:\n";
        yaml << "- duration:\n";
        yaml << "    nanoseconds: " << duration_ns << "\n";
        yaml << "  message_count: " << msg_count << "\n";
        yaml << "  path: " << filename << "\n";
        yaml << "  starting_time:\n";
        yaml << "    nanoseconds_since_epoch: " << start_time << "\n";

        // Message info
        yaml << "message_count: " << msg_count << "\n";
        yaml << "relative_file_paths:\n";
        yaml << "- " << filename << "\n";
        yaml << "ros_distro: rosbags\n";
        yaml << "starting_time:\n";
        yaml << "  nanoseconds_since_epoch: " << start_time << "\n";
        yaml << "storage_identifier: sqlite3\n";

        // Topics with message counts
        yaml << "topics_with_message_count:\n";
        for (const auto &ch: channels) {
            int64_t ch_msg_count = 0;
            if (mcap_stats) {
                auto it = mcap_stats->channelMessageCounts.find(ch.mcap_channel_id);
                if (it != mcap_stats->channelMessageCounts.end()) {
                    ch_msg_count = static_cast<int64_t>(it->second);
                }
            }

            yaml << "- message_count: " << ch_msg_count << "\n";
            yaml << "  topic_metadata:\n";
            yaml << "    name: " << ch.topic_name << "\n";
            yaml << "    type: " << ch.topic_type << "\n";
            yaml << "    serialization_format: " << ch.message_encoding << "\n";
            yaml << "    offered_qos_profiles: ''\n";
            yaml << "    type_description_hash: " << ch.type_hash << "\n";
        }

        yaml << "version: " << kRosbag2MetadataYamlVersion << "\n";
        return yaml.str();
    }

    // ============================================================================
    // McapToSqliteConverter Implementation
    // ============================================================================

    ConversionResult McapToSqliteConverter::convert(
            const std::string &mcap_path,
            const std::string &sqlite_path,
            const ConversionOptions &options) {
        ConversionResult result;
        const auto start_time = std::chrono::steady_clock::now();

        progress_callback_ = options.on_progress;
        error_callback_ = options.on_error;

        // ------------------------------------------------------------------------
        // Open and read MCAP file
        // ------------------------------------------------------------------------
        mcap::McapReader mcap_reader;
        if (!mcap_reader.open(mcap_path).ok()) {
            result.success = false;
            result.error_message = "Failed to open MCAP file: " + mcap_path;
            return result;
        }

        std::string summary_problem;
        const auto read_status = mcap_reader.readSummary(
                mcap::ReadSummaryMethod::AllowFallbackScan,
                [&](const mcap::Status &problem) {
                    summary_problem = problem.message;
                });

        if (!read_status.ok() && read_status.code != mcap::StatusCode::MissingStatistics) {
            result.success = false;
            result.error_message = "Failed to read MCAP summary: " +
                                   (summary_problem.empty() ? read_status.message
                                                            : summary_problem);
            return result;
        }

        // ------------------------------------------------------------------------
        // Extract channels and schemas from MCAP
        // ------------------------------------------------------------------------
        std::vector<ChannelInfo> channels;
        std::unordered_map<mcap::SchemaId, std::string> schema_data_map;

        if (!extractChannelsAndSchemas(mcap_reader, channels, schema_data_map)) {
            result.success = false;
            result.error_message = "Failed to extract channels from MCAP";
            return result;
        }

        // ------------------------------------------------------------------------
        // Create and configure SQLite database
        // ------------------------------------------------------------------------
        sqlite3 *raw_db = nullptr;
        if (sqlite3_open(sqlite_path.c_str(), &raw_db) != SQLITE_OK) {
            result.success = false;
            result.error_message = "Failed to create SQLite file";
            return result;
        }
        SqliteDbGuard db(raw_db);

        std::string sql_error;
        if (!ExecSql(db.get(), kPragmaJournalMode, sql_error) ||
            !ExecSql(db.get(), kPragmaLockingMode, sql_error) ||
            !ExecSql(db.get(), kPragmaSynchronous, sql_error) ||
            !ExecSql(db.get(), kPragmaTempStore, sql_error) ||
            !ExecSql(db.get(), kPragmaCacheSize, sql_error)) {
            result.success = false;
            result.error_message = "Failed to configure SQLite: " + sql_error;
            return result;
        }

        // ------------------------------------------------------------------------
        // Create tables
        // ------------------------------------------------------------------------
        struct CreateTableInfo {
            const char *sql;
            const char *error_prefix;
        };

        const CreateTableInfo tables[] = {
                {.sql = kCreateSchemaTable, .error_prefix = "schema table"},
                {.sql = kCreateMetadataTable, .error_prefix = "metadata table"},
                {.sql = kCreateTopicsTable, .error_prefix = "topics table"},
                {.sql = kCreateMessageDefinitionsTable, .error_prefix = "message_definitions table"},
                {.sql = kCreateMessagesTable, .error_prefix = "messages table"},
                {.sql = kCreateTimestampIndex, .error_prefix = "index"}};

        for (const auto &table_info: tables) {
            if (!ExecSql(db.get(), table_info.sql, sql_error)) {
                result.success = false;
                result.error_message = std::string("Failed to create ") +
                                       table_info.error_prefix + ": " + sql_error;
                return result;
            }
        }

        // ------------------------------------------------------------------------
        // Insert schema version
        // ------------------------------------------------------------------------
        sqlite3_stmt *stmt = nullptr;
        const char *insert_schema = "INSERT INTO schema (schema_version, ros_distro) VALUES (?, ?)";

        if (sqlite3_prepare_v2(db.get(), insert_schema, -1, &stmt, nullptr) != SQLITE_OK) {
            result.success = false;
            result.error_message = "Failed to prepare schema insert";
            return result;
        }

        sqlite3_bind_int(stmt, 1, kRosbag2SchemaVersion);
        sqlite3_bind_text(stmt, 2, kRosDistro, -1, SQLITE_STATIC);
        const int rc = sqlite3_step(stmt);
        sqlite3_finalize(stmt);

        if (rc != SQLITE_DONE) {
            result.success = false;
            result.error_message = "Failed to insert schema version";
            return result;
        }

        // ------------------------------------------------------------------------
        // Insert metadata
        // ------------------------------------------------------------------------
        const auto &mcap_stats = mcap_reader.statistics();
        int64_t mcap_start_time = 0;
        int64_t mcap_end_time = 0;
        uint64_t message_count = 0;

        if (mcap_stats) {
            mcap_start_time = static_cast<int64_t>(mcap_stats->messageStartTime);
            mcap_end_time = static_cast<int64_t>(mcap_stats->messageEndTime);
            message_count = mcap_stats->messageCount;
        }

        const std::string filename = ExtractFilename(sqlite_path);
        const std::string metadata_yaml = generateMetadataYaml(
                filename, mcap_start_time, mcap_end_time, message_count, channels, mcap_stats);

        const char *insert_metadata = "INSERT INTO metadata (id, metadata_version, metadata) VALUES (?, ?, ?)";
        if (sqlite3_prepare_v2(db.get(), insert_metadata, -1, &stmt, nullptr) != SQLITE_OK) {
            result.success = false;
            result.error_message = "Failed to prepare metadata insert";
            return result;
        }

        sqlite3_bind_int(stmt, 1, 0);
        sqlite3_bind_int(stmt, 2, kRosbag2MetadataVersion);
        sqlite3_bind_text(stmt, 3, metadata_yaml.c_str(), -1, SQLITE_STATIC);
        const int metadata_rc = sqlite3_step(stmt);
        sqlite3_finalize(stmt);

        if (metadata_rc != SQLITE_DONE) {
            result.success = false;
            result.error_message = "Failed to insert metadata";
            return result;
        }

        // ------------------------------------------------------------------------
        // Insert message_definitions
        // ------------------------------------------------------------------------
        sqlite3_stmt *msg_def_stmt = nullptr;
        const char *insert_msg_def =
                "INSERT INTO message_definitions (topic_type, encoding, encoded_message_definition, type_description_hash) VALUES (?, ?, ?, ?)";

        if (sqlite3_prepare_v2(db.get(), insert_msg_def, -1, &msg_def_stmt, nullptr) != SQLITE_OK) {
            result.success = false;
            result.error_message = "Failed to prepare message_definitions insert";
            return result;
        }

        for (const auto &[schema_id, schema_data]: schema_data_map) {
            const auto &schema = mcap_reader.schema(schema_id);
            if (!schema) continue;

            sqlite3_bind_text(msg_def_stmt, 1, schema->name.c_str(), -1, SQLITE_STATIC);
            sqlite3_bind_text(msg_def_stmt, 2, schema->encoding.c_str(), -1, SQLITE_STATIC);
            sqlite3_bind_text(msg_def_stmt, 3, schema_data.c_str(),
                              static_cast<int>(schema_data.size()), SQLITE_TRANSIENT);
            sqlite3_bind_text(msg_def_stmt, 4, "", -1, SQLITE_STATIC);// type_description_hash

            sqlite3_step(msg_def_stmt);
            sqlite3_reset(msg_def_stmt);
        }
        sqlite3_finalize(msg_def_stmt);

        // ------------------------------------------------------------------------
        // Insert topics
        // ------------------------------------------------------------------------
        std::unordered_map<std::string, int64_t> topic_id_map;
        sqlite3_stmt *topic_stmt = nullptr;
        const char *insert_topic =
                "INSERT INTO topics (name, type, serialization_format, offered_qos_profiles, type_description_hash) VALUES (?, ?, ?, ?, ?)";

        if (sqlite3_prepare_v2(db.get(), insert_topic, -1, &topic_stmt, nullptr) != SQLITE_OK) {
            result.success = false;
            result.error_message = "Failed to prepare topic insert";
            return result;
        }

        for (const auto &channel_info: channels) {
            sqlite3_bind_text(topic_stmt, 1, channel_info.topic_name.c_str(), -1, SQLITE_STATIC);
            sqlite3_bind_text(topic_stmt, 2, channel_info.topic_type.c_str(), -1, SQLITE_STATIC);
            sqlite3_bind_text(topic_stmt, 3, channel_info.message_encoding.c_str(), -1, SQLITE_STATIC);
            sqlite3_bind_text(topic_stmt, 4, channel_info.offered_qos_profiles.c_str(), -1, SQLITE_STATIC);
            sqlite3_bind_text(topic_stmt, 5, channel_info.type_hash.c_str(), -1, SQLITE_STATIC);

            const int topic_rc = sqlite3_step(topic_stmt);
            sqlite3_reset(topic_stmt);

            if (topic_rc != SQLITE_DONE) {
                result.success = false;
                result.error_message = "Failed to insert topic";
                sqlite3_finalize(topic_stmt);
                return result;
            }

            topic_id_map[channel_info.topic_name] = sqlite3_last_insert_rowid(db.get());
        }
        sqlite3_finalize(topic_stmt);

        // ------------------------------------------------------------------------
        // Convert messages
        // ------------------------------------------------------------------------
        if (!convertMessages(mcap_reader, db.get(), topic_id_map, channels, options, result.stats)) {
            result.success = false;
            result.error_message = "Failed to convert messages";
            return result;
        }

        // ------------------------------------------------------------------------
        // Calculate elapsed time
        // ------------------------------------------------------------------------
        const auto end_time = std::chrono::steady_clock::now();
        result.stats.elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                          end_time - start_time)
                                          .count();

        result.success = true;
        return result;
    }

    bool McapToSqliteConverter::extractChannelsAndSchemas(
            mcap::McapReader &reader,
            std::vector<ChannelInfo> &channels,
            std::unordered_map<mcap::SchemaId, std::string> &schema_data_map) {
        const auto &mcap_channels = reader.channels();
        const auto &mcap_schemas = reader.schemas();

        // Extract schema data
        for (const auto &[schema_id, schema_ptr]: mcap_schemas) {
            const char *schema_data_ptr = reinterpret_cast<const char *>(schema_ptr->data.data());
            schema_data_map[schema_id] = std::string(schema_data_ptr, schema_ptr->data.size());
        }

        // Extract channels
        channels.reserve(mcap_channels.size());
        for (const auto &[channel_id, mcap_channel]: mcap_channels) {
            ChannelInfo info;
            info.mcap_channel_id = mcap_channel->id;
            info.topic_name = mcap_channel->topic;
            info.message_encoding = mcap_channel->messageEncoding;

            // Get schema name
            const auto &schema_ptr = reader.schema(mcap_channel->schemaId);
            if (schema_ptr) {
                info.topic_type = schema_ptr->name;
            }

            // Extract metadata
            auto hash_it = mcap_channel->metadata.find("topic_type_hash");
            if (hash_it != mcap_channel->metadata.end()) {
                info.type_hash = hash_it->second;
            }

            auto qos_it = mcap_channel->metadata.find("offered_qos_profiles");
            if (qos_it != mcap_channel->metadata.end()) {
                info.offered_qos_profiles = qos_it->second;
            }

            channels.push_back(std::move(info));
        }

        return !channels.empty();
    }

    bool McapToSqliteConverter::convertMessages(
            mcap::McapReader &reader,
            sqlite3 *db,
            const std::unordered_map<std::string, int64_t> &topic_id_map,
            const std::vector<ChannelInfo> &channels,
            [[maybe_unused]] const ConversionOptions &options,
            ConversionStats &stats) {
        // Build channel ID to topic name map
        std::unordered_map<mcap::ChannelId, std::string> channel_map;
        for (const auto &ch: channels) {
            channel_map[ch.mcap_channel_id] = ch.topic_name;
        }

        // Get total message count for progress tracking
        const auto &mcap_stats = reader.statistics();
        stats.total_messages = mcap_stats ? static_cast<int64_t>(mcap_stats->messageCount) : 0;
        stats.total_topics = static_cast<int64_t>(channels.size());
        int64_t converted_count = 0;
        std::string read_problem;

        // Problem callback for MCAP reader
        auto onProblem = [this, &converted_count, &read_problem](const mcap::Status &problem) {
            read_problem = problem.message;
            if (error_callback_) {
                error_callback_("MCAP read problem: " + problem.message, converted_count);
            }
        };

        // Prepare message insert statement
        sqlite3_stmt *insert_stmt = nullptr;
        const char *insert_msg = "INSERT INTO messages (topic_id, timestamp, data) VALUES (?, ?, ?)";

        if (sqlite3_prepare_v2(db, insert_msg, -1, &insert_stmt, nullptr) != SQLITE_OK) {
            return false;
        }

        StmtGuard stmt_guard(insert_stmt);

        // Begin transaction for bulk insert (major performance optimization)
        char *errmsg = nullptr;
        if (sqlite3_exec(db, "BEGIN TRANSACTION;", nullptr, nullptr, &errmsg) != SQLITE_OK) {
            if (errmsg) {
                const auto error = std::string(errmsg);
                sqlite3_free(errmsg);
                if (error_callback_) {
                    error_callback_("Failed to begin transaction: " + error, 0);
                }
            }
            return false;
        }
        errmsg = nullptr;

        TransactionGuard tx_guard(db);

        // Read messages from MCAP
        auto messages = reader.readMessages(onProblem);
        for (const auto &message_view: messages) {
            const auto &mcap_channel = message_view.channel;
            const auto &mcap_message = message_view.message;

            // Find topic id
            const auto it = channel_map.find(mcap_channel->id);
            if (it == channel_map.end()) {
                if (error_callback_) {
                    error_callback_("Unknown channel_id: " + std::to_string(mcap_channel->id),
                                    converted_count);
                }
                stats.failed_messages++;
                return false;
            }

            const std::string &topic_name = it->second;
            const int64_t topic_id = topic_id_map.at(topic_name);

            // Bind and insert message
            sqlite3_bind_int64(insert_stmt, 1, topic_id);
            sqlite3_bind_int64(insert_stmt, 2, static_cast<int64_t>(mcap_message.logTime));
            sqlite3_bind_blob(insert_stmt, 3, mcap_message.data,
                              static_cast<int>(mcap_message.dataSize), SQLITE_STATIC);

            const int step_rc = sqlite3_step(insert_stmt);
            sqlite3_reset(insert_stmt);

            if (step_rc != SQLITE_DONE) {
                if (error_callback_) {
                    error_callback_("Failed to write message to SQLite", converted_count);
                }
                stats.failed_messages++;
                return false;
            }

            stats.converted_messages++;
            converted_count++;

            // Report progress periodically
            if (progress_callback_ && converted_count % kProgressReportInterval == 0) {
                progress_callback_(converted_count, stats.total_messages, "Converting messages...");
            }
        }

        // Commit transaction
        if (sqlite3_exec(db, "COMMIT;", nullptr, nullptr, &errmsg) != SQLITE_OK) {
            if (errmsg) {
                const auto error = std::string(errmsg);
                sqlite3_free(errmsg);
                if (error_callback_) {
                    error_callback_("Failed to commit transaction: " + error, converted_count);
                }
            }
            return false;
        }
        tx_guard.commit();

        stmt_guard.reset();// Release statement before guard destroys it
        return read_problem.empty();
    }

}// namespace rosbag_io::converter
