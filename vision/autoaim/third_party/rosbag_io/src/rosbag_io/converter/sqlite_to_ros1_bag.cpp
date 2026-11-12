/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/converter/sqlite_to_ros1_bag.hpp"
#include <chrono>
#include <unordered_map>

namespace rosbag_io::converter {

    // ============================================================================
    // Constants
    // ============================================================================

    constexpr int kProgressReportInterval = 1000;

    // ============================================================================
    // SqliteToRos1BagConverter Implementation
    // ============================================================================

    ConversionResult SqliteToRos1BagConverter::convert(
            const std::string &sqlite_path,
            const std::string &bag_path,
            const ConversionOptions &options) {

        ConversionResult result;
        const auto start_time = std::chrono::steady_clock::now();

        progress_callback_ = options.on_progress;
        error_callback_ = options.on_error;

        // ------------------------------------------------------------------------
        // Open SQLite database
        // ------------------------------------------------------------------------
        rosbag_io::storage::SqliteStorage sqlite;
        if (!sqlite.open(sqlite_path, rosbag_io::storage::SqliteStorage::OpenMode::ReadOnly)) {
            result.success = false;
            result.error_message = "Failed to open SQLite database: " + sqlite_path;
            return result;
        }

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
        // Create ROS1 bag writer
        // ------------------------------------------------------------------------
        rosbag_io::rosbag::BagWriter writer(bag_path);

        // ------------------------------------------------------------------------
        // Create connections for each channel
        // ------------------------------------------------------------------------
        std::unordered_map<int64_t, uint32_t> topic_id_to_conn_id;
        for (auto &channel: channels) {
            channel.conn_id = writer.create_connection(
                    channel.topic_name,
                    channel.message_type);
            topic_id_to_conn_id[channel.sqlite_topic_id] = channel.conn_id;
        }

        // ------------------------------------------------------------------------
        // Convert messages
        // ------------------------------------------------------------------------
        if (!convertMessages(sqlite, writer, channels, options, result.stats)) {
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

    bool SqliteToRos1BagConverter::extractChannels(
            rosbag_io::storage::SqliteStorage &sqlite,
            std::vector<ChannelInfo> &channels) {

        auto topics = sqlite.get_all_topics();
        channels.reserve(topics.size());

        for (const auto &topic: topics) {
            ChannelInfo info;
            info.sqlite_topic_id = topic.id;
            info.topic_name = topic.name;
            info.message_type = topic.type;
            info.serialization_format = topic.serialization_format;
            info.type_hash = topic.type_description_hash;
            info.offered_qos_profiles = topic.offered_qos_profiles;
            info.conn_id = 0;

            channels.push_back(std::move(info));
        }

        return !channels.empty();
    }

    bool SqliteToRos1BagConverter::convertMessages(
            rosbag_io::storage::SqliteStorage &sqlite,
            rosbag_io::rosbag::BagWriter &writer,
            const std::vector<ChannelInfo> &channels,
            [[maybe_unused]] const ConversionOptions &options,
            ConversionStats &stats) {

        // Build sqlite_topic_id to connection ID map
        std::unordered_map<int64_t, uint32_t> topic_id_to_conn;
        for (const auto &ch: channels) {
            topic_id_to_conn[ch.sqlite_topic_id] = ch.conn_id;
        }

        // Get total message count for progress tracking
        stats.total_messages = sqlite.get_message_count();
        stats.total_topics = static_cast<int64_t>(channels.size());
        int64_t converted_count = 0;

        // Stream messages from SQLite and write to ROS1 bag
        bool success = true;

        sqlite.read_all_messages([&](const rosbag_io::storage::MessageData &msg_data) {
            if (!success) {
                return;
            }
            const auto it = topic_id_to_conn.find(msg_data.topic_id);
            if (it == topic_id_to_conn.end()) {
                if (error_callback_) {
                    error_callback_("Unknown topic_id: " + std::to_string(msg_data.topic_id),
                                    converted_count);
                }
                stats.failed_messages++;
                success = false;
                return;
            }

            uint32_t conn_id = it->second;

            uint32_t sec = static_cast<uint32_t>(msg_data.timestamp / 1000000000LL);
            uint32_t nsec = static_cast<uint32_t>(msg_data.timestamp % 1000000000LL);

            try {
                std::vector<uint8_t> data(msg_data.data.size());
                std::transform(msg_data.data.begin(), msg_data.data.end(), data.begin(),
                               [](std::byte b) { return std::to_integer<uint8_t>(b); });
                writer.write_message(conn_id, sec, nsec, data);
                stats.converted_messages++;
            } catch (const std::exception &e) {
                if (error_callback_) {
                    error_callback_("Failed to write message: " + std::string(e.what()),
                                    converted_count);
                }
                stats.failed_messages++;
                success = false;
                return;
            }

            converted_count++;

            // Report progress periodically
            if (progress_callback_ && converted_count % kProgressReportInterval == 0) {
                progress_callback_(converted_count, stats.total_messages,
                                   "Converting messages...");
            }
        });

        return success;
    }

}// namespace rosbag_io::converter
