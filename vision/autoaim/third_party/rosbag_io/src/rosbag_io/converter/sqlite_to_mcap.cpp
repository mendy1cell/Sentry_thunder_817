/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/converter/sqlite_to_mcap.hpp"
#include <chrono>
#include <string_view>
#include <unordered_map>
#include <unordered_set>

namespace rosbag_io::converter {

    // ============================================================================
    // Constants
    // ============================================================================

    constexpr int kProgressReportInterval = 1000;

    // ============================================================================
    // RAII Helper Classes
    // ============================================================================

    // RAII guard for MCAP writer cleanup
    class McapWriterGuard {
    public:
        explicit McapWriterGuard(mcap::McapWriter &writer, bool close_on_destroy = false)
            : writer_(writer), close_on_destroy_(close_on_destroy) {}

        ~McapWriterGuard() {
            if (close_on_destroy_) {
                writer_.close();
            } else {
                writer_.terminate();
            }
        }

        McapWriterGuard(const McapWriterGuard &) = delete;
        McapWriterGuard &operator=(const McapWriterGuard &) = delete;

        void setCloseOnDestroy(bool close) { close_on_destroy_ = close; }

    private:
        mcap::McapWriter &writer_;
        bool close_on_destroy_;
    };

    // ============================================================================
    // SqliteToMcapConverter Implementation
    // ============================================================================

    ConversionResult SqliteToMcapConverter::convert(
            const std::string &sqlite_path,
            const std::string &mcap_path,
            const ConversionOptions &options) {
        ConversionResult result;
        const auto start_time = std::chrono::steady_clock::now();

        progress_callback_ = options.on_progress;
        error_callback_ = options.on_error;

        // ------------------------------------------------------------------------
        // Open SQLite database for reading
        // ------------------------------------------------------------------------
        rosbag_io::storage::SqliteStorage sqlite;
        if (!sqlite.open(sqlite_path, rosbag_io::storage::SqliteStorage::OpenMode::ReadOnly)) {
            result.success = false;
            result.error_message = "Failed to open SQLite file: " + sqlite_path;
            return result;
        }

        // ------------------------------------------------------------------------
        // Create MCAP writer
        // ------------------------------------------------------------------------
        mcap::McapWriter mcap_writer;
        mcap::McapWriterOptions writer_options = createMcapOptions(options);
        writer_options.profile = "ros2";

        if (!mcap_writer.open(mcap_path, writer_options).ok()) {
            result.success = false;
            result.error_message = "Failed to create MCAP file: " + mcap_path;
            return result;
        }

        McapWriterGuard writer_guard(mcap_writer, /*close_on_destroy=*/false);

        // ------------------------------------------------------------------------
        // Extract channels from SQLite
        // ------------------------------------------------------------------------
        std::vector<ChannelInfo> channels;
        if (!extractChannels(sqlite, channels)) {
            result.success = false;
            result.error_message = "Failed to extract channels from SQLite";
            return result;
        }

        // ------------------------------------------------------------------------
        // Extract message definitions from SQLite
        // ------------------------------------------------------------------------
        std::unordered_map<std::string, mcap::SchemaId> topic_type_to_schema_id;
        if (!extractMessageDefinitions(sqlite, mcap_writer, topic_type_to_schema_id, result.stats)) {
            result.success = false;
            result.error_message = "Failed to extract message definitions from SQLite";
            return result;
        }

        // ------------------------------------------------------------------------
        // Create MCAP channels
        // ------------------------------------------------------------------------
        if (!createMcapChannels(mcap_writer, channels, topic_type_to_schema_id)) {
            result.success = false;
            result.error_message = "Failed to create MCAP channels";
            return result;
        }

        // ------------------------------------------------------------------------
        // Convert messages
        // ------------------------------------------------------------------------
        if (!convertMessages(sqlite, mcap_writer, channels, options, result.stats)) {
            result.success = false;
            result.error_message = "Failed to convert messages";
            return result;
        }

        // ------------------------------------------------------------------------
        // Calculate elapsed time and close MCAP writer
        // ------------------------------------------------------------------------
        writer_guard.setCloseOnDestroy(true);

        const auto end_time = std::chrono::steady_clock::now();
        result.stats.elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                          end_time - start_time)
                                          .count();

        result.success = true;
        return result;
    }

    bool SqliteToMcapConverter::extractChannels(
            rosbag_io::storage::SqliteStorage &sqlite,
            std::vector<ChannelInfo> &channels) {
        auto topics = sqlite.get_all_topics();
        channels.reserve(topics.size());

        for (const auto &topic: topics) {
            ChannelInfo info;
            info.sqlite_topic_id = topic.id;
            info.topic_name = topic.name;
            info.message_encoding = topic.serialization_format;
            info.topic_type = topic.type;
            info.type_hash = topic.type_description_hash;
            info.offered_qos_profiles = topic.offered_qos_profiles;
            channels.push_back(std::move(info));
        }

        return true;// Allow empty channels (no topics) to proceed
    }

    bool SqliteToMcapConverter::extractMessageDefinitions(
            rosbag_io::storage::SqliteStorage &sqlite,
            mcap::McapWriter &writer,
            std::unordered_map<std::string, mcap::SchemaId> &topic_type_to_schema_id,
            ConversionStats &stats) {
        auto msg_defs = sqlite.get_all_message_definitions();

        // If database has message_definitions, use them
        if (!msg_defs.empty()) {
            for (const auto &msg_def: msg_defs) {
                mcap::Schema schema(
                        msg_def.topic_type,
                        msg_def.encoding,
                        msg_def.encoded_message_definition);
                writer.addSchema(schema);
                topic_type_to_schema_id[msg_def.topic_type] = schema.id;
            }
            stats.total_schemas = static_cast<int64_t>(msg_defs.size());
            return true;
        }

        // Otherwise, create schemas with empty data but correct names
        // This allows ros2 bag play to recognize the topic types
        auto topics = sqlite.get_all_topics();
        std::unordered_set<std::string> seen_types;

        for (const auto &topic: topics) {
            if (seen_types.contains(topic.type)) {
                continue;// Already created schema for this type
            }

            // Create schema with empty data but with the correct type name
            mcap::Schema schema(topic.type, "ros2msg", "");
            writer.addSchema(schema);
            topic_type_to_schema_id[topic.type] = schema.id;
            seen_types.insert(topic.type);
        }

        stats.total_schemas = static_cast<int64_t>(seen_types.size());
        return true;
    }

    bool SqliteToMcapConverter::createMcapChannels(
            mcap::McapWriter &writer,
            std::vector<ChannelInfo> &channels,
            const std::unordered_map<std::string, mcap::SchemaId> &topic_type_to_schema_id) {
        mcap::KeyValueMap metadata;

        for (auto &channel_info: channels) {
            // Build metadata map
            metadata.clear();
            if (!channel_info.topic_type.empty()) {
                metadata["topic_type"] = channel_info.topic_type;
            }
            if (!channel_info.type_hash.empty()) {
                metadata["topic_type_hash"] = channel_info.type_hash;
            }
            if (!channel_info.offered_qos_profiles.empty()) {
                metadata["offered_qos_profiles"] = channel_info.offered_qos_profiles;
            }

            // Find schema ID for this topic type
            mcap::SchemaId schema_id = 0;
            auto it = topic_type_to_schema_id.find(channel_info.topic_type);
            if (it != topic_type_to_schema_id.end()) {
                schema_id = it->second;
            }

            // Create MCAP channel
            mcap::Channel channel(
                    channel_info.topic_name,
                    channel_info.message_encoding,
                    schema_id,
                    metadata);

            writer.addChannel(channel);

            // Store the MCAP-assigned channel ID
            channel_info.mcap_channel_id = channel.id;
        }

        return true;
    }

    bool SqliteToMcapConverter::convertMessages(
            rosbag_io::storage::SqliteStorage &sqlite,
            mcap::McapWriter &writer,
            const std::vector<ChannelInfo> &channels,
            [[maybe_unused]] const ConversionOptions &options,
            ConversionStats &stats) {
        // Build sqlite_topic_id to channel info map for efficient lookup
        std::unordered_map<int64_t, const ChannelInfo *> topic_id_to_channel;
        topic_id_to_channel.reserve(channels.size());

        for (const auto &ch: channels) {
            topic_id_to_channel[ch.sqlite_topic_id] = &ch;
        }

        // Get total message count for progress tracking
        stats.total_messages = sqlite.get_message_count();
        stats.total_topics = static_cast<int64_t>(channels.size());
        int64_t converted_count = 0;

        bool success = true;

        // Stream messages from SQLite
        sqlite.read_all_messages([&](const rosbag_io::storage::MessageData &msg_data) {
            if (!success) {
                return;
            }
            const auto it = topic_id_to_channel.find(msg_data.topic_id);

            if (it == topic_id_to_channel.end()) {
                if (error_callback_) {
                    error_callback_("Unknown topic_id: " + std::to_string(msg_data.topic_id),
                                    converted_count);
                }
                stats.failed_messages++;
                success = false;
                return;
            }

            const ChannelInfo *channel_info = it->second;

            // Create MCAP message
            mcap::Message message;
            message.channelId = channel_info->mcap_channel_id;
            message.sequence = 0;// Auto-generated
            message.logTime = static_cast<uint64_t>(msg_data.timestamp);
            message.publishTime = static_cast<uint64_t>(msg_data.timestamp);
            message.data = reinterpret_cast<const std::byte *>(msg_data.data.data());
            message.dataSize = msg_data.data.size();

            // Write to MCAP
            const mcap::Status status = writer.write(message);
            if (!status.ok()) {
                if (error_callback_) {
                    error_callback_("Failed to write message: " + status.message, converted_count);
                }
                stats.failed_messages++;
                success = false;
                return;
            }

            stats.converted_messages++;
            converted_count++;

            // Report progress periodically
            if (progress_callback_ && converted_count % kProgressReportInterval == 0) {
                progress_callback_(converted_count, stats.total_messages,
                                   "Converting messages...");
            }
        });

        return success;
    }

    mcap::McapWriterOptions SqliteToMcapConverter::createMcapOptions(
            const ConversionOptions &options) {
        mcap::McapWriterOptions writer_options("");

        writer_options.chunkSize = static_cast<uint64_t>(options.mcap_chunk_size);

        // Set compression based on options - use string_view to avoid allocations
        if (options.compress_mcap) {
            const std::string_view compression_sv(options.mcap_compression);
            if (compression_sv == "zstd") {
                writer_options.compression = mcap::Compression::Zstd;
            } else if (compression_sv == "lz4") {
                writer_options.compression = mcap::Compression::Lz4;
            } else {
                writer_options.compression = mcap::Compression::None;
            }
        } else {
            writer_options.compression = mcap::Compression::None;
        }

        return writer_options;
    }

}// namespace rosbag_io::converter
