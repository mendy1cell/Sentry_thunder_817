/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/reader.hpp"
#include "rosbag_io/writer.hpp"

#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char **argv) {
    if (argc != 2) {
        std::cerr << "Usage: " << argv[0] << " <output.bag|output.db3|output.mcap>\n";
        return 2;
    }

    const std::string output_path = argv[1];
    const std::vector<std::vector<std::byte>> payloads = {
            {std::byte{0x01}, std::byte{0x02}, std::byte{0x03}},
            {},
            {std::byte{0xfe}, std::byte{0xff}}};

    try {
        rosbag_io::BagFormat written_format = rosbag_io::BagFormat::Auto;
        {
            // Writer infers the output format from the extension. Serialized
            // payloads are deliberately opaque: rosbag_io preserves bytes and
            // metadata without requiring ROS or ROS typesupport.
            rosbag_io::Writer writer(output_path);
            written_format = writer.format();
            writer.add_topic({.name = "/example/bytes",
                              .type = "example_msgs/msg/Bytes",
                              .serialization_format = "cdr",
                              .schema_encoding = "ros2msg",
                              .schema_data = "uint8[] data\n"});
            for (size_t index = 0; index < payloads.size(); ++index) {
                writer.write({.topic_name = "/example/bytes",
                              .receive_timestamp =
                                      1'000'000'000ULL + index * 1'000'000ULL,
                              .send_timestamp =
                                      999'000'000ULL + index * 1'000'000ULL,
                              .sequence = static_cast<uint32_t>(index),
                              .data = payloads[index]});
            }
            writer.close();
        }

        rosbag_io::Reader reader(output_path);
        if (reader.format() != written_format || reader.topics().size() != 1 ||
            reader.message_count() != payloads.size()) {
            std::cerr << "Round-trip metadata verification failed\n";
            return 1;
        }

        size_t index = 0;
        while (reader.has_next()) {
            const rosbag_io::SerializedMessage message = reader.read_next();
            if (index >= payloads.size() || message.topic_name != "/example/bytes" ||
                message.data != payloads[index]) {
                std::cerr << "Round-trip payload verification failed\n";
                return 1;
            }
            ++index;
        }
        if (index != payloads.size()) {
            std::cerr << "Round-trip message count verification failed\n";
            return 1;
        }

        std::cout << "Round-trip succeeded: " << rosbag_io::format_name(reader.format())
                  << ", " << reader.message_count() << " messages, " << output_path
                  << '\n';
        return 0;
    } catch (const std::exception &exception) {
        std::cerr << "Error: " << exception.what() << '\n';
        return 1;
    }
}
