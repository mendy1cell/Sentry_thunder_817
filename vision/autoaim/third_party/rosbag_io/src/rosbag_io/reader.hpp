/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/rosbag_types.hpp"
#include <memory>
#include <optional>
#include <utility>

namespace rosbag_io {

    class Reader {
    public:
        explicit Reader(const std::string &path);
        ~Reader();

        Reader(Reader &&) noexcept;
        Reader &operator=(Reader &&) noexcept;
        Reader(const Reader &) = delete;
        Reader &operator=(const Reader &) = delete;

        [[nodiscard]] BagFormat format() const;
        [[nodiscard]] const std::vector<TopicMetadata> &topics() const;
        [[nodiscard]] uint64_t message_count() const;
        [[nodiscard]] std::optional<std::pair<uint64_t, uint64_t>> time_range() const;
        [[nodiscard]] bool has_next();
        SerializedMessage read_next();
        std::optional<SerializedMessage> read_first(const std::string &topic);
        void seek(uint64_t receive_timestamp);

    private:
        class Impl;
        std::unique_ptr<Impl> impl_;
    };

}// namespace rosbag_io
