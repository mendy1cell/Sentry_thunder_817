/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/converter/conversion_types.hpp"
#include "rosbag_io/storage/ros1_bag_reader.hpp"
#include "rosbag_io/storage/sqlite_storage.hpp"
#include <string>

namespace rosbag_io::converter {

    class Ros1BagToSqliteConverter {
    public:
        ConversionResult convert(const std::string &bag_path,
                                 const std::string &sqlite_path,
                                 const ConversionOptions &options);

        ProgressCallback progress_callback_;
        ErrorCallback error_callback_;

    private:
        struct ChannelInfo {
            std::string topic_name;
            std::string message_type;
            std::string serialization_format = "ros1";
            std::string offered_qos_profiles = "";
            std::string type_hash = "";
            uint32_t conn_id = 0;
        };

        bool extractChannels(rosbag_io::rosbag::BagReader &reader,
                             std::vector<ChannelInfo> &channels);

        bool convertMessages(rosbag_io::rosbag::BagReader &reader,
                             rosbag_io::storage::SqliteStorage &sqlite,
                             const std::vector<ChannelInfo> &channels,
                             const ConversionOptions &options,
                             ConversionStats &stats);

        static std::string generateMetadataYaml(const std::string &filename,
                                                int64_t start_time,
                                                int64_t end_time,
                                                uint64_t msg_count,
                                                const std::vector<ChannelInfo> &channels);

        static std::string extractFilename(const std::string &path);

        friend class Converter;
    };

}// namespace rosbag_io::converter
