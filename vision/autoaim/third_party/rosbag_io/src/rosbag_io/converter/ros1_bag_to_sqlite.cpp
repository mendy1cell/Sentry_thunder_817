/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/converter/ros1_bag_to_sqlite.hpp"
#include <chrono>
#include <sstream>
#include <unordered_map>

namespace rosbag_io::converter {

    // ============================================================================
    // Constants
    // ============================================================================

    constexpr int kProgressReportInterval = 1000;
    constexpr int kRosbag2MetadataYamlVersion = 8;
    constexpr char kRosDistro[] = "noetic";

    // ============================================================================
    // Helper Functions
    // ============================================================================

    std::string Ros1BagToSqliteConverter::extractFilename(const std::string &path) {
        const size_t pos = path.find_last_of("/\\");
        return (pos == std::string::npos) ? path : path.substr(pos + 1);
    }

    std::string Ros1BagToSqliteConverter::generateMetadataYaml(
            const std::string &filename,
            int64_t start_time,
            int64_t end_time,
            uint64_t msg_count,
            const std::vector<ChannelInfo> &channels) {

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
        yaml << "ros_distro: " << kRosDistro << "\n";
        yaml << "starting_time:\n";
        yaml << "  nanoseconds_since_epoch: " << start_time << "\n";
        yaml << "storage_identifier: sqlite3\n";

        // Topics with message counts
        yaml << "topics_with_message_count:\n";
        for (const auto &ch: channels) {
            yaml << "- message_count: 0\n";// We don't track per-topic count easily
            yaml << "  topic_metadata:\n";
            yaml << "    name: " << ch.topic_name << "\n";
            yaml << "    type: " << ch.message_type << "\n";
            yaml << "    serialization_format: " << ch.serialization_format << "\n";
            yaml << "    offered_qos_profiles: ''\n";
            yaml << "    type_description_hash: " << ch.type_hash << "\n";
        }

        yaml << "version: " << kRosbag2MetadataYamlVersion << "\n";
        return yaml.str();
    }

    // ============================================================================
    // Ros1BagToSqliteConverter Implementation
    // ============================================================================

    ConversionResult Ros1BagToSqliteConverter::convert(
            const std::string &bag_path,
            const std::string &sqlite_path,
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
        // Extract channels from bag
        // ------------------------------------------------------------------------
        std::vector<ChannelInfo> channels;
        if (!extractChannels(*reader, channels)) {
            result.success = false;
            result.error_message = "Failed to extract channels from ROS1 bag";
            return result;
        }

        // ------------------------------------------------------------------------
        // Create SQLite database
        // ------------------------------------------------------------------------
        rosbag_io::storage::SqliteStorage sqlite;
        if (!sqlite.create(sqlite_path)) {
            result.success = false;
            result.error_message = "Failed to create SQLite database: " + sqlite_path;
            return result;
        }

        // ------------------------------------------------------------------------
        // Insert topics
        // ------------------------------------------------------------------------
        std::unordered_map<std::string, int64_t> topic_id_map;
        for (const auto &channel_info: channels) {
            int64_t topic_id = sqlite.create_topic(
                    channel_info.topic_name,
                    channel_info.message_type,
                    channel_info.serialization_format,
                    channel_info.type_hash);

            if (topic_id < 0) {
                result.success = false;
                result.error_message = "Failed to create topic: " + channel_info.topic_name;
                return result;
            }

            topic_id_map[channel_info.topic_name] = topic_id;
        }

        // ------------------------------------------------------------------------
        // Convert messages
        // ------------------------------------------------------------------------
        if (!convertMessages(*reader, sqlite, channels, options, result.stats)) {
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

    bool Ros1BagToSqliteConverter::extractChannels(
            rosbag_io::rosbag::BagReader &reader,
            std::vector<ChannelInfo> &channels) {

        auto topics = reader.get_topics();
        channels.reserve(topics.size());

        for (const auto &topic: topics) {
            ChannelInfo info;
            info.topic_name = topic;
            info.message_type = reader.get_message_type(topic);
            info.conn_id = reader.get_connection_id(topic);

            // For ROS1, use empty hash and default serialization format
            info.type_hash = "";
            info.serialization_format = "ros1";
            info.offered_qos_profiles = "";

            channels.push_back(std::move(info));
        }

        return !channels.empty();
    }

    bool Ros1BagToSqliteConverter::convertMessages(
            rosbag_io::rosbag::BagReader &reader,
            rosbag_io::storage::SqliteStorage &sqlite,
            const std::vector<ChannelInfo> &channels,
            const ConversionOptions &options,
            ConversionStats &stats) {

        (void) options;// Not used yet

        // Build topic name to topic id map
        std::unordered_map<std::string, int64_t> topic_name_to_id;
        for (const auto &ch: channels) {
            int64_t topic_id = sqlite.get_topic_id(ch.topic_name);
            if (topic_id >= 0) {
                topic_name_to_id[ch.topic_name] = topic_id;
            }
        }

        // Estimate total message count (just use channel count as placeholder)
        stats.total_topics = static_cast<int64_t>(channels.size());
        stats.total_messages = 0;// We'll count as we go
        int64_t converted_count = 0;
        // Read messages from each topic
        bool first_topic = true;
        int64_t first_timestamp = 0;
        int64_t last_timestamp = 0;

        for (const auto &ch: channels) {
            auto it = topic_name_to_id.find(ch.topic_name);
            if (it == topic_name_to_id.end()) {
                if (error_callback_) {
                    error_callback_("Unknown topic: " + ch.topic_name, converted_count);
                }
                return false;
            }

            int64_t topic_id = it->second;

            try {
                auto messages = reader.read_all_messages(ch.topic_name);

                if (stats.total_messages == 0) {
                    // First pass: estimate total
                    stats.total_messages = static_cast<int64_t>(messages.size());
                } else {
                    stats.total_messages += static_cast<int64_t>(messages.size());
                }

                for (const auto &msg_info: messages) {
                    int64_t timestamp = static_cast<int64_t>(msg_info.sec) * 1000000000LL +
                                        static_cast<int64_t>(msg_info.nsec);

                    if (first_topic || timestamp < first_timestamp) {
                        first_timestamp = timestamp;
                        first_topic = false;
                    }
                    if (timestamp > last_timestamp) {
                        last_timestamp = timestamp;
                    }

                    const std::vector<uint8_t> &msg_data = msg_info.data;
                    std::vector<std::byte> data(msg_data.size());
                    std::transform(msg_data.begin(), msg_data.end(), data.begin(),
                                   [](uint8_t b) { return std::byte(b); });

                    int64_t msg_id = sqlite.write_message(topic_id, timestamp, data);
                    if (msg_id < 0) {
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

}// namespace rosbag_io::converter
