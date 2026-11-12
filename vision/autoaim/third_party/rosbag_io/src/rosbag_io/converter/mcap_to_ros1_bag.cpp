/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/converter/mcap_to_ros1_bag.hpp"
#include <chrono>
#include <unordered_map>

namespace rosbag_io::converter {

    // ============================================================================
    // Constants
    // ============================================================================

    constexpr int kProgressReportInterval = 1000;

    // ============================================================================
    // McapToRos1BagConverter Implementation
    // ============================================================================

    ConversionResult McapToRos1BagConverter::convert(
            const std::string &mcap_path,
            const std::string &bag_path,
            const ConversionOptions &options) {

        ConversionResult result;
        const auto start_time = std::chrono::steady_clock::now();

        progress_callback_ = options.on_progress;
        error_callback_ = options.on_error;

        // ------------------------------------------------------------------------
        // Open MCAP file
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
        // Extract channels from MCAP
        // ------------------------------------------------------------------------
        std::vector<ChannelInfo> channels;
        if (!extractChannelsAndSchemas(mcap_reader, channels)) {
            result.success = false;
            result.error_message = "Failed to extract channels from MCAP";
            return result;
        }

        // ------------------------------------------------------------------------
        // Create ROS1 bag writer
        // ------------------------------------------------------------------------
        rosbag_io::rosbag::BagWriter writer(bag_path);

        // ------------------------------------------------------------------------
        // Create connections for each channel
        // ------------------------------------------------------------------------
        std::unordered_map<mcap::ChannelId, uint32_t> channel_id_to_conn_id;
        for (auto &channel: channels) {
            channel.conn_id = writer.create_connection(
                    channel.topic_name,
                    channel.message_type);
            channel_id_to_conn_id[channel.mcap_channel_id] = channel.conn_id;
        }

        // ------------------------------------------------------------------------
        // Convert messages
        // ------------------------------------------------------------------------
        if (!convertMessages(mcap_reader, writer, channels, options, result.stats)) {
            result.success = false;
            result.error_message = "Failed to convert messages";
            return result;
        }

        // ------------------------------------------------------------------------
        // Calculate elapsed time and close bag
        // ------------------------------------------------------------------------
        const auto end_time = std::chrono::steady_clock::now();
        result.stats.elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                          end_time - start_time)
                                          .count();

        writer.close();
        result.success = true;
        return result;
    }

    bool McapToRos1BagConverter::extractChannelsAndSchemas(
            mcap::McapReader &reader,
            std::vector<ChannelInfo> &channels) {

        const auto &mcap_channels = reader.channels();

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
                info.message_type = schema_ptr->name;
            } else {
                info.message_type = "unknown/msg/Unknown";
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

            info.conn_id = 0;
            channels.push_back(std::move(info));
        }

        return !channels.empty();
    }

    bool McapToRos1BagConverter::convertMessages(
            mcap::McapReader &reader,
            rosbag_io::rosbag::BagWriter &writer,
            const std::vector<ChannelInfo> &channels,
            const ConversionOptions &options,
            ConversionStats &stats) {

        (void) options;// Not used yet

        // Build channel ID to connection ID map
        std::unordered_map<mcap::ChannelId, uint32_t> channel_id_to_conn;
        for (const auto &ch: channels) {
            channel_id_to_conn[ch.mcap_channel_id] = ch.conn_id;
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

        // Read messages from MCAP
        auto messages = reader.readMessages(onProblem);
        for (const auto &message_view: messages) {
            const auto &mcap_channel = message_view.channel;
            const auto &mcap_message = message_view.message;

            // Find connection ID
            auto it = channel_id_to_conn.find(mcap_channel->id);
            if (it == channel_id_to_conn.end()) {
                if (error_callback_) {
                    error_callback_("Unknown channel_id: " + std::to_string(mcap_channel->id),
                                    converted_count);
                }
                stats.failed_messages++;
                return false;
            }

            uint32_t conn_id = it->second;

            // Parse timestamp
            uint32_t sec = static_cast<uint32_t>(mcap_message.logTime / 1000000000ULL);
            uint32_t nsec = static_cast<uint32_t>(mcap_message.logTime % 1000000000ULL);

            // Convert message data
            std::vector<uint8_t> data(mcap_message.dataSize);
            std::memcpy(data.data(), mcap_message.data, mcap_message.dataSize);

            try {
                writer.write_message(conn_id, sec, nsec, data);
                stats.converted_messages++;
            } catch (const std::exception &e) {
                if (error_callback_) {
                    error_callback_("Failed to write message: " + std::string(e.what()),
                                    converted_count);
                }
                stats.failed_messages++;
                return false;
            }

            converted_count++;

            // Report progress periodically
            if (progress_callback_ && converted_count % kProgressReportInterval == 0) {
                progress_callback_(converted_count, stats.total_messages,
                                   "Converting messages...");
            }
        }

        return read_problem.empty();
    }

}// namespace rosbag_io::converter
