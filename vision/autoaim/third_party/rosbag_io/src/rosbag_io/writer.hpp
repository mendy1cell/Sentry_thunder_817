/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/rosbag_types.hpp"
#include <memory>

namespace rosbag_io {

    class Writer {
    public:
        explicit Writer(const std::string &path,
                        WriterOptions options = {});
        ~Writer();

        Writer(Writer &&) noexcept;
        Writer &operator=(Writer &&) noexcept;
        Writer(const Writer &) = delete;
        Writer &operator=(const Writer &) = delete;

        uint64_t add_topic(const TopicMetadata &topic);
        void write(const SerializedMessage &message);
        void close();
        [[nodiscard]] BagFormat format() const;

    private:
        class Impl;
        std::unique_ptr<Impl> impl_;
    };

}// namespace rosbag_io
