/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/converter/conversion_types.hpp"
#include "rosbag_io/storage/sqlite_storage.hpp"
#include <mcap/writer.hpp>
#include <unordered_map>
#include <vector>

namespace rosbag_io::converter {

    class SqliteToMcapConverter {
    public:
        ConversionResult convert(
                const std::string &sqlite_path,
                const std::string &mcap_path,
                const ConversionOptions &options);

    private:
        struct ChannelInfo {
            int64_t sqlite_topic_id;
            mcap::ChannelId mcap_channel_id;
            std::string topic_name;
            std::string message_encoding;
            std::string topic_type;
            std::string type_hash;
            std::string offered_qos_profiles;
        };

        // Helper methods
        static bool extractChannels(rosbag_io::storage::SqliteStorage &sqlite,
                                    std::vector<ChannelInfo> &channels);

        static bool extractMessageDefinitions(
                rosbag_io::storage::SqliteStorage &sqlite,
                mcap::McapWriter &writer,
                std::unordered_map<std::string, mcap::SchemaId> &topic_type_to_schema_id,
                ConversionStats &stats);

        static bool createMcapChannels(
                mcap::McapWriter &writer,
                std::vector<ChannelInfo> &channels,
                const std::unordered_map<std::string, mcap::SchemaId> &topic_type_to_schema_id);

        bool convertMessages(rosbag_io::storage::SqliteStorage &sqlite,
                             mcap::McapWriter &writer,
                             const std::vector<ChannelInfo> &channels,
                             const ConversionOptions &options,
                             ConversionStats &stats);

        static mcap::McapWriterOptions createMcapOptions(const ConversionOptions &options);

        ProgressCallback progress_callback_;
        ErrorCallback error_callback_;

        friend class Converter;
    };

}// namespace rosbag_io::converter
