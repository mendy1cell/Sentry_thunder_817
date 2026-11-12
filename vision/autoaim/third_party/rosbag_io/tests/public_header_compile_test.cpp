/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#if defined(TEST_READER_HEADER)
#include "rosbag_io/reader.hpp"
using PublicApiType = rosbag_io::Reader;
#elif defined(TEST_WRITER_HEADER)
#include "rosbag_io/writer.hpp"
using PublicApiType = rosbag_io::Writer;
#elif defined(TEST_DECODER_HEADER)
#include "rosbag_io/message_decoder.hpp"
using PublicApiType = rosbag_io::message::Imu;
#elif defined(TEST_CONVERTER_HEADER)
#include "rosbag_io/converter/converter.hpp"
using PublicApiType = rosbag_io::converter::Converter;
#elif defined(TEST_SQLITE_HEADER)
#include "rosbag_io/storage/sqlite_storage.hpp"
using PublicApiType = rosbag_io::storage::SqliteStorage;
#elif defined(TEST_ROS1_READER_HEADER)
#include "rosbag_io/storage/ros1_bag_reader.hpp"
using PublicApiType = rosbag_io::rosbag::BagReader;
#elif defined(TEST_ROS1_WRITER_HEADER)
#include "rosbag_io/storage/ros1_bag_writer.hpp"
using PublicApiType = rosbag_io::rosbag::BagWriter;
#elif defined(TEST_CDR_HEADER)
#include "rosbag_io/serialization/cdr_serialization.hpp"
using PublicApiType = decltype(&rosbag_io::serialization::calculate_cdr_serialized_size<int>);
#elif defined(TEST_ROS1_MESSAGES_HEADER)
#include "rosbag_io/message/ros1_messages.hpp"
using PublicApiType = rosbag_io::sensor_msgs::Imu;
#elif defined(TEST_ROS2_MESSAGES_HEADER)
#include "rosbag_io/message/ros2_messages.hpp"
using PublicApiType = rosbag_io::sensor_msgs::Imu;
#else
#error "A public header test selector must be defined"
#endif

namespace {
    [[maybe_unused]] constexpr auto public_api_type_size = sizeof(PublicApiType);
}
