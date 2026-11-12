/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/converter/ros1_bag_to_mcap.hpp"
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
    // Ros1BagToMcapConverter Implementation
    // ============================================================================

    ConversionResult Ros1BagToMcapConverter::convert(
            const std::string &bag_path,
            const std::string &mcap_path,
            const ConversionOptions &options) {

        ConversionResult result;
        const auto start_time = std::chrono::steady_clock::now();

        progress_callback_ = options.on_progress;
        error_callback_ = options.on_error;

        // ------------------------------------------------------------------------
        // Open ROS1 bag
        // ------------------------------------------------------------------------
        std::unique_ptr<rosbag_io::rosbag::BagReader> reader;
        try {
            reader = std::make_unique<rosbag_io::rosbag::BagReader>(bag_path);
        } catch (const std::exception &e) {
            result.success = false;
            result.error_message = "Failed to open ROS1 bag: " + std::string(e.what());
            return result;
        }

        // ------------------------------------------------------------------------
        // Create MCAP writer
        // ------------------------------------------------------------------------
        mcap::McapWriter mcap_writer;
        mcap::McapWriterOptions writer_options = createMcapOptions(options);
        writer_options.profile = "ros1";

        if (!mcap_writer.open(mcap_path, writer_options).ok()) {
            result.success = false;
            result.error_message = "Failed to create MCAP file: " + mcap_path;
            return result;
        }

        McapWriterGuard writer_guard(mcap_writer, /*close_on_destroy=*/false);

        // ------------------------------------------------------------------------
        // Extract channels from bag
        // ------------------------------------------------------------------------
        std::vector<ChannelInfo> channels;
        if (!extractChannels(*reader, channels)) {
            result.success = false;
            result.error_message = "Failed to extract channels from ROS1 bag";
            return result;
        }

        // ------------------------------------------------------------------------
        // Create MCAP schemas
        // ------------------------------------------------------------------------
        std::unordered_map<std::string, mcap::SchemaId> type_to_schema_id;
        if (!createMcapSchemas(mcap_writer, channels, type_to_schema_id, result.stats)) {
            result.success = false;
            result.error_message = "Failed to create MCAP schemas";
            return result;
        }

        // ------------------------------------------------------------------------
        // Create MCAP channels
        // ------------------------------------------------------------------------
        if (!createMcapChannels(mcap_writer, channels, type_to_schema_id)) {
            result.success = false;
            result.error_message = "Failed to create MCAP channels";
            return result;
        }

        // ------------------------------------------------------------------------
        // Convert messages
        // ------------------------------------------------------------------------
        if (!convertMessages(*reader, mcap_writer, channels, options, result.stats)) {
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

    bool Ros1BagToMcapConverter::extractChannels(
            rosbag_io::rosbag::BagReader &reader,
            std::vector<ChannelInfo> &channels) {

        auto topics = reader.get_topics();
        channels.reserve(topics.size());

        for (const auto &topic: topics) {
            ChannelInfo info;
            info.topic_name = topic;
            info.message_type = reader.get_message_type(topic);
            info.message_encoding = "ros1";
            info.conn_id = reader.get_connection_id(topic);

            // For ROS1, use empty hash and default values
            info.type_hash = "";
            info.offered_qos_profiles = "";

            channels.push_back(std::move(info));
        }

        return !channels.empty();
    }

    bool Ros1BagToMcapConverter::createMcapSchemas(
            mcap::McapWriter &writer,
            const std::vector<ChannelInfo> &channels,
            std::unordered_map<std::string, mcap::SchemaId> &type_to_schema_id,
            ConversionStats &stats) {

        std::unordered_set<std::string> seen_types;

        for (const auto &channel: channels) {
            if (seen_types.contains(channel.message_type)) {
                continue;// Already created schema for this type
            }

            // Create schema with empty data but with the correct type name
            // For ROS1, we don't have the .msg definitions easily accessible
            mcap::Schema schema(channel.message_type, "ros1msg", "");
            writer.addSchema(schema);
            type_to_schema_id[channel.message_type] = schema.id;
            seen_types.insert(channel.message_type);
        }

        stats.total_schemas = static_cast<int64_t>(seen_types.size());
        return true;
    }

    bool Ros1BagToMcapConverter::createMcapChannels(
            mcap::McapWriter &writer,
            std::vector<ChannelInfo> &channels,
            const std::unordered_map<std::string, mcap::SchemaId> &type_to_schema_id) {

        mcap::KeyValueMap metadata;

        for (auto &channel_info: channels) {
            // Build metadata map
            metadata.clear();
            if (!channel_info.message_type.empty()) {
                metadata["topic_type"] = channel_info.message_type;
            }
            if (!channel_info.type_hash.empty()) {
                metadata["topic_type_hash"] = channel_info.type_hash;
            }
            if (!channel_info.offered_qos_profiles.empty()) {
                metadata["offered_qos_profiles"] = channel_info.offered_qos_profiles;
            }

            // Find schema ID for this topic type
            mcap::SchemaId schema_id = 0;
            auto it = type_to_schema_id.find(channel_info.message_type);
            if (it != type_to_schema_id.end()) {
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

    bool Ros1BagToMcapConverter::convertMessages(
            rosbag_io::rosbag::BagReader &reader,
            mcap::McapWriter &writer,
            const std::vector<ChannelInfo> &channels,
            [[maybe_unused]] const ConversionOptions &options,
            ConversionStats &stats) {

        // Build topic name to channel info map for efficient lookup
        std::unordered_map<std::string, const ChannelInfo *> topic_name_to_channel;
        topic_name_to_channel.reserve(channels.size());

        for (const auto &ch: channels) {
            topic_name_to_channel[ch.topic_name] = &ch;
        }

        // First pass: estimate total message count
        stats.total_topics = static_cast<int64_t>(channels.size());
        stats.total_messages = 0;

        for (const auto &ch: channels) {
            const auto messages = reader.read_all_messages(ch.topic_name);
            stats.total_messages += static_cast<int64_t>(messages.size());
        }

        int64_t converted_count = 0;

        // Second pass: convert messages
        for (const auto &ch: channels) {
            auto it = topic_name_to_channel.find(ch.topic_name);
            if (it == topic_name_to_channel.end()) {
                return false;
            }

            const ChannelInfo *channel_info = it->second;

            try {
                auto messages = reader.read_all_messages(ch.topic_name);

                for (const auto &msg_info: messages) {
                    uint64_t timestamp = static_cast<uint64_t>(msg_info.sec) * 1000000000ULL +
                                         static_cast<uint64_t>(msg_info.nsec);

                    // Create MCAP message
                    mcap::Message message;
                    message.channelId = channel_info->mcap_channel_id;
                    message.sequence = 0;// Auto-generated
                    message.logTime = timestamp;
                    message.publishTime = timestamp;
                    message.data = reinterpret_cast<const std::byte *>(msg_info.data.data());
                    message.dataSize = msg_info.data.size();

                    // Write to MCAP
                    const mcap::Status status = writer.write(message);
                    if (!status.ok()) {
                        if (error_callback_) {
                            error_callback_("Failed to write message: " + status.message,
                                            converted_count);
                        }
                        stats.failed_messages++;
                        return false;
                    }

                    stats.converted_messages++;
                    converted_count++;

                    // Report progress periodically
                    if (progress_callback_ && converted_count % kProgressReportInterval == 0) {
                        progress_callback_(converted_count, stats.total_messages,
                                           "Converting messages...");
                    }
                }
            } catch (const std::exception &e) {
                if (error_callback_) {
                    error_callback_("Error reading topic " + ch.topic_name + ": " + e.what(),
                                    converted_count);
                }
                stats.failed_messages++;
                return false;
            }
        }

        return true;
    }

    mcap::McapWriterOptions Ros1BagToMcapConverter::createMcapOptions(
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
