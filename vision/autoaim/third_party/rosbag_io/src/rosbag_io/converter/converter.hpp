/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/converter/conversion_types.hpp"
#include <string>

namespace rosbag_io::converter {

    class Converter {
    public:
        Converter();
        ~Converter();

        // SQLite ↔ MCAP conversion
        ConversionResult sqliteToMcap(
                const std::string &sqlite_path,
                const std::string &mcap_path,
                const ConversionOptions &options = ConversionOptions());

        ConversionResult mcapToSqlite(
                const std::string &mcap_path,
                const std::string &sqlite_path,
                const ConversionOptions &options = ConversionOptions());

        // ROS1 Bag ↔ SQLite conversion
        ConversionResult ros1BagToSqlite(
                const std::string &bag_path,
                const std::string &sqlite_path,
                const ConversionOptions &options = ConversionOptions());

        // ROS1 Bag ↔ MCAP conversion
        ConversionResult ros1BagToMcap(
                const std::string &bag_path,
                const std::string &mcap_path,
                const ConversionOptions &options = ConversionOptions());

        // SQLite → ROS1 Bag conversion
        ConversionResult sqliteToRos1Bag(
                const std::string &sqlite_path,
                const std::string &bag_path,
                const ConversionOptions &options = ConversionOptions());

        // MCAP → ROS1 Bag conversion
        ConversionResult mcapToRos1Bag(
                const std::string &mcap_path,
                const std::string &bag_path,
                const ConversionOptions &options = ConversionOptions());

        // Set progress callback
        void setProgressCallback(ProgressCallback callback);

        // Set error callback
        void setErrorCallback(ErrorCallback callback);

    private:
        ProgressCallback progress_callback_;
        ErrorCallback error_callback_;
    };

}// namespace rosbag_io::converter
