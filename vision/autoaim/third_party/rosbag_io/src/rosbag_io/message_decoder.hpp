/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/message/decoded_messages.hpp"
#include <cstddef>
#include <string>
#include <vector>

namespace rosbag_io {

    message::PointCloud2 decode_point_cloud2(
            const std::vector<std::byte> &data,
            const std::string &serialization_format);
    message::Imu decode_imu(const std::vector<std::byte> &data,
                            const std::string &serialization_format);
    message::Odometry decode_odometry(
            const std::vector<std::byte> &data,
            const std::string &serialization_format);
    message::CompressedImage decode_compressed_image(
            const std::vector<std::byte> &data,
            const std::string &serialization_format);
    message::Image decode_image(
            const std::vector<std::byte> &data,
            const std::string &serialization_format);
    message::NavSatFix decode_nav_sat_fix(
            const std::vector<std::byte> &data,
            const std::string &serialization_format);
    message::GnssObservations decode_gnss_observations(
            const std::vector<std::byte> &data,
            const std::string &serialization_format);
    message::GnssEphemeris decode_gnss_ephemeris(
            const std::vector<std::byte> &data,
            const std::string &serialization_format);
    message::GnssGlonassEphemeris decode_gnss_glonass_ephemeris(
            const std::vector<std::byte> &data,
            const std::string &serialization_format);
    message::GnssIonosphereParameters decode_gnss_ionosphere_parameters(
            const std::vector<std::byte> &data,
            const std::string &serialization_format);
    message::GnssReceiverPvt decode_gnss_receiver_pvt(
            const std::vector<std::byte> &data,
            const std::string &serialization_format);
    message::LivoxCustomMessage decode_livox_custom_message(
            const std::vector<std::byte> &data,
            const std::string &serialization_format);

}// namespace rosbag_io
