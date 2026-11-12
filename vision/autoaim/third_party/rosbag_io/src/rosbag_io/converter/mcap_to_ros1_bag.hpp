/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/converter/conversion_types.hpp"
#include "rosbag_io/storage/ros1_bag_writer.hpp"
#include <mcap/reader.hpp>
#include <string>

namespace rosbag_io::converter {

    class McapToRos1BagConverter {
    public:
        ConversionResult convert(const std::string &mcap_path,
                                 const std::string &bag_path,
                                 const ConversionOptions &options);

        ProgressCallback progress_callback_;
        ErrorCallback error_callback_;

    private:
        struct ChannelInfo {
            mcap::ChannelId mcap_channel_id;
            uint32_t conn_id;
            std::string topic_name;
            std::string message_type;
            std::string message_encoding;
            std::string type_hash;
            std::string offered_qos_profiles;
        };

        bool extractChannelsAndSchemas(mcap::McapReader &reader,
                                       std::vector<ChannelInfo> &channels);

        bool convertMessages(mcap::McapReader &reader,
                             rosbag_io::rosbag::BagWriter &writer,
                             const std::vector<ChannelInfo> &channels,
                             const ConversionOptions &options,
                             ConversionStats &stats);

        friend class Converter;
    };

}// namespace rosbag_io::converter
