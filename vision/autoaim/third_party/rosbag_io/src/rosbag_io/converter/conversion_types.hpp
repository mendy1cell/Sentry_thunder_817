/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <cstdint>
#include <functional>
#include <string>

namespace rosbag_io::converter {

    // Progress callback type
    using ProgressCallback = std::function<void(int64_t current, int64_t total, const std::string &message)>;

    // Error callback type
    using ErrorCallback = std::function<void(const std::string &error, int64_t message_index)>;

    // Conversion statistics
    struct ConversionStats {
        int64_t total_messages = 0;
        int64_t converted_messages = 0;
        int64_t failed_messages = 0;
        int64_t total_topics = 0;
        int64_t total_schemas = 0;
        int64_t elapsed_ms = 0;
    };

    // Conversion options
    struct ConversionOptions {
        bool compress_mcap = true;
        std::string mcap_compression = "zstd";// "zstd", "lz4", or ""
        int64_t mcap_chunk_size = 1024 * 768; // Default MCAP chunk size
        bool preserve_message_order = true;
        ProgressCallback on_progress;
        ErrorCallback on_error;
    };

    // Conversion result
    struct ConversionResult {
        bool success = false;
        ConversionStats stats;
        std::string error_message;
    };

}// namespace rosbag_io::converter
