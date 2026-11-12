/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rosbag_io {

    enum class BagFormat {
        Auto,
        Ros1Bag,
        Ros2Sqlite,
        Mcap,
    };

    enum class Compression {
        None,
        Zstd,
        Lz4,
    };

    struct TopicMetadata {
        uint64_t id = 0;
        std::string name;
        std::string type;
        std::string serialization_format;
        std::string offered_qos_profiles;
        std::string type_description_hash;
        std::string schema_encoding;
        std::string schema_data;
        std::string md5sum;
    };

    struct SerializedMessage {
        std::string topic_name;
        uint64_t receive_timestamp = 0;
        uint64_t send_timestamp = 0;
        uint32_t sequence = 0;
        std::vector<std::byte> data;
    };

    struct WriterOptions {
        BagFormat format = BagFormat::Auto;
        Compression compression = Compression::Zstd;
        uint64_t chunk_size = 768 * 1024;
        std::string profile;
    };

    [[nodiscard]] const char *format_name(BagFormat format);

}// namespace rosbag_io
