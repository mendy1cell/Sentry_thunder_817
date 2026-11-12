/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/converter/conversion_types.hpp"
#include "rosbag_io/storage/ros1_bag_reader.hpp"
#include <mcap/reader.hpp>
#include <mcap/writer.hpp>
#include <string>

namespace rosbag_io::converter {

    class Ros1BagToMcapConverter {
    public:
        ConversionResult convert(const std::string &bag_path,
                                 const std::string &mcap_path,
                                 const ConversionOptions &options);

        ProgressCallback progress_callback_;
        ErrorCallback error_callback_;

    private:
        struct ChannelInfo {
            std::string topic_name;
            std::string message_type;
            std::string message_encoding = "ros1";
            std::string type_hash;
            std::string offered_qos_profiles;
            uint32_t conn_id = 0;
            mcap::ChannelId mcap_channel_id = 0;
        };

        bool extractChannels(rosbag_io::rosbag::BagReader &reader,
                             std::vector<ChannelInfo> &channels);

        bool createMcapSchemas(mcap::McapWriter &writer,
                               const std::vector<ChannelInfo> &channels,
                               std::unordered_map<std::string, mcap::SchemaId> &type_to_schema_id,
                               ConversionStats &stats);

        bool createMcapChannels(mcap::McapWriter &writer,
                                std::vector<ChannelInfo> &channels,
                                const std::unordered_map<std::string, mcap::SchemaId> &type_to_schema_id);

        bool convertMessages(rosbag_io::rosbag::BagReader &reader,
                             mcap::McapWriter &writer,
                             const std::vector<ChannelInfo> &channels,
                             const ConversionOptions &options,
                             ConversionStats &stats);

        static mcap::McapWriterOptions createMcapOptions(const ConversionOptions &options);

        friend class Converter;
    };

}// namespace rosbag_io::converter
