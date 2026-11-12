/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/converter/conversion_types.hpp"
#include <mcap/reader.hpp>
#include <optional>
#include <sqlite3.h>
#include <string>
#include <unordered_map>
#include <vector>

namespace rosbag_io::converter {

    class McapToSqliteConverter {
    public:
        ConversionResult convert(
                const std::string &mcap_path,
                const std::string &sqlite_path,
                const ConversionOptions &options);

    private:
        struct ChannelInfo {
            mcap::ChannelId mcap_channel_id;
            std::string topic_name;
            std::string message_encoding;
            std::string topic_type;
            std::string type_hash;
            std::string offered_qos_profiles;
        };

        // Helper methods
        bool extractChannelsAndSchemas(
                mcap::McapReader &reader,
                std::vector<ChannelInfo> &channels,
                std::unordered_map<mcap::SchemaId, std::string> &schema_data_map);

        bool convertMessages(
                mcap::McapReader &reader,
                sqlite3 *db,
                const std::unordered_map<std::string, int64_t> &topic_id_map,
                const std::vector<ChannelInfo> &channels,
                const ConversionOptions &options,
                ConversionStats &stats);

        // Generate rosbag2 metadata YAML
        [[nodiscard]] static std::string generateMetadataYaml(
                const std::string &filename,
                int64_t start_time,
                int64_t end_time,
                uint64_t msg_count,
                const std::vector<ChannelInfo> &channels,
                const std::optional<mcap::Statistics> &mcap_stats);

        ProgressCallback progress_callback_;
        ErrorCallback error_callback_;

        friend class Converter;
    };

}// namespace rosbag_io::converter
