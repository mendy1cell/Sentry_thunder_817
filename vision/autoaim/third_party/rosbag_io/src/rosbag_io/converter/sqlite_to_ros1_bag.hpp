/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/converter/conversion_types.hpp"
#include "rosbag_io/storage/ros1_bag_writer.hpp"
#include "rosbag_io/storage/sqlite_storage.hpp"
#include <string>

namespace rosbag_io::converter {

    class SqliteToRos1BagConverter {
    public:
        ConversionResult convert(const std::string &sqlite_path,
                                 const std::string &bag_path,
                                 const ConversionOptions &options);

        ProgressCallback progress_callback_;
        ErrorCallback error_callback_;

    private:
        struct ChannelInfo {
            int64_t sqlite_topic_id;
            uint32_t conn_id;
            std::string topic_name;
            std::string message_type;
            std::string serialization_format;
            std::string type_hash;
            std::string offered_qos_profiles;
        };

        bool extractChannels(rosbag_io::storage::SqliteStorage &sqlite,
                             std::vector<ChannelInfo> &channels);

        bool convertMessages(rosbag_io::storage::SqliteStorage &sqlite,
                             rosbag_io::rosbag::BagWriter &writer,
                             const std::vector<ChannelInfo> &channels,
                             const ConversionOptions &options,
                             ConversionStats &stats);

        friend class Converter;
    };

}// namespace rosbag_io::converter
