/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/converter/converter.hpp"
#include "rosbag_io/converter/mcap_to_ros1_bag.hpp"
#include "rosbag_io/converter/mcap_to_sqlite.hpp"
#include "rosbag_io/converter/ros1_bag_to_mcap.hpp"
#include "rosbag_io/converter/ros1_bag_to_sqlite.hpp"
#include "rosbag_io/converter/sqlite_to_mcap.hpp"
#include "rosbag_io/converter/sqlite_to_ros1_bag.hpp"
#include <exception>
#include <utility>

namespace rosbag_io::converter {

    namespace {

        template<typename Function>
        ConversionResult convert_with_error_propagation(
                const ErrorCallback &error_callback, Function &&function) {
            try {
                return function();
            } catch (const std::exception &exception) {
                if (error_callback) {
                    error_callback(exception.what(), -1);
                }
                return {.success = false,
                        .stats = {},
                        .error_message = exception.what()};
            } catch (...) {
                constexpr const char *message = "unknown rosbag conversion error";
                if (error_callback) {
                    error_callback(message, -1);
                }
                return {.success = false, .stats = {}, .error_message = message};
            }
        }

    }// namespace

    Converter::Converter() = default;

    Converter::~Converter() = default;

    void Converter::setProgressCallback(ProgressCallback callback) {
        progress_callback_ = std::move(callback);
    }

    void Converter::setErrorCallback(ErrorCallback callback) {
        error_callback_ = std::move(callback);
    }

    ConversionResult Converter::sqliteToMcap(
            const std::string &sqlite_path,
            const std::string &mcap_path,
            const ConversionOptions &options) {
        SqliteToMcapConverter converter;
        converter.progress_callback_ = progress_callback_;
        converter.error_callback_ = error_callback_;
        return convert_with_error_propagation(error_callback_, [&] {
            return converter.convert(sqlite_path, mcap_path, options);
        });
    }

    ConversionResult Converter::mcapToSqlite(
            const std::string &mcap_path,
            const std::string &sqlite_path,
            const ConversionOptions &options) {
        McapToSqliteConverter converter;
        converter.progress_callback_ = progress_callback_;
        converter.error_callback_ = error_callback_;
        return convert_with_error_propagation(error_callback_, [&] {
            return converter.convert(mcap_path, sqlite_path, options);
        });
    }

    ConversionResult Converter::ros1BagToSqlite(
            const std::string &bag_path,
            const std::string &sqlite_path,
            const ConversionOptions &options) {
        Ros1BagToSqliteConverter converter;
        converter.progress_callback_ = progress_callback_;
        converter.error_callback_ = error_callback_;
        return convert_with_error_propagation(error_callback_, [&] {
            return converter.convert(bag_path, sqlite_path, options);
        });
    }

    ConversionResult Converter::ros1BagToMcap(
            const std::string &bag_path,
            const std::string &mcap_path,
            const ConversionOptions &options) {
        Ros1BagToMcapConverter converter;
        converter.progress_callback_ = progress_callback_;
        converter.error_callback_ = error_callback_;
        return convert_with_error_propagation(error_callback_, [&] {
            return converter.convert(bag_path, mcap_path, options);
        });
    }

    ConversionResult Converter::sqliteToRos1Bag(
            const std::string &sqlite_path,
            const std::string &bag_path,
            const ConversionOptions &options) {
        SqliteToRos1BagConverter converter;
        converter.progress_callback_ = progress_callback_;
        converter.error_callback_ = error_callback_;
        return convert_with_error_propagation(error_callback_, [&] {
            return converter.convert(sqlite_path, bag_path, options);
        });
    }

    ConversionResult Converter::mcapToRos1Bag(
            const std::string &mcap_path,
            const std::string &bag_path,
            const ConversionOptions &options) {
        McapToRos1BagConverter converter;
        converter.progress_callback_ = progress_callback_;
        converter.error_callback_ = error_callback_;
        return convert_with_error_propagation(error_callback_, [&] {
            return converter.convert(mcap_path, bag_path, options);
        });
    }

}// namespace rosbag_io::converter
