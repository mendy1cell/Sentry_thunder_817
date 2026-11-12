/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/reader.hpp"
#include <chrono>
#include <filesystem>
#include <iostream>

int main(int argc, char **argv) {
    if (argc < 2) {
        std::cerr << "usage: rosbag_io_probe BAG...\n";
        return 2;
    }
    std::cout << "format\tfile_bytes\ttopics\tmessages\tduration_s\tsampled_messages\t"
                 "sampled_bytes\tmonotonic\tseek_ok\topen_ms\tsample_ms\tpath\n";
    bool success = true;
    for (int argument = 1; argument < argc; ++argument) {
        const std::string path = argv[argument];
        try {
            const auto open_start = std::chrono::steady_clock::now();
            rosbag_io::Reader reader(path);
            const auto open_end = std::chrono::steady_clock::now();
            constexpr size_t sample_limit = 256;
            size_t sampled_messages = 0;
            size_t sampled_bytes = 0;
            uint64_t previous_timestamp = 0;
            bool monotonic = true;
            const auto sample_start = std::chrono::steady_clock::now();
            while (sampled_messages < sample_limit && reader.has_next()) {
                const rosbag_io::SerializedMessage message = reader.read_next();
                if (sampled_messages != 0 &&
                    message.receive_timestamp < previous_timestamp) {
                    monotonic = false;
                }
                previous_timestamp = message.receive_timestamp;
                sampled_bytes += message.data.size();
                ++sampled_messages;
            }
            const auto sample_end = std::chrono::steady_clock::now();
            const auto range = reader.time_range();
            bool seek_ok = true;
            double duration = 0.0;
            if (range) {
                duration = static_cast<double>(range->second - range->first) * 1e-9;
                const uint64_t midpoint =
                        range->first + (range->second - range->first) / 2;
                reader.seek(midpoint);
                seek_ok = reader.has_next() &&
                          reader.read_next().receive_timestamp >= midpoint;
            }
            success = success && sampled_messages != 0 && monotonic && seek_ok;
            const auto milliseconds = [](auto duration_value) {
                return std::chrono::duration<double, std::milli>(duration_value)
                        .count();
            };
            std::cout << rosbag_io::format_name(reader.format()) << '\t'
                      << std::filesystem::file_size(path) << '\t'
                      << reader.topics().size() << '\t' << reader.message_count()
                      << '\t' << duration << '\t' << sampled_messages << '\t'
                      << sampled_bytes << '\t' << monotonic << '\t' << seek_ok
                      << '\t' << milliseconds(open_end - open_start) << '\t'
                      << milliseconds(sample_end - sample_start) << '\t' << path
                      << '\n';
        } catch (const std::exception &exception) {
            success = false;
            std::cout << "ERROR\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t" << path
                      << " (" << exception.what() << ")\n";
        }
    }
    return success ? 0 : 1;
}
