/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/storage/ros1_bag_reader.hpp"
#include <cstdint>
#include <fstream>
#include <map>
#include <sqlite3.h>
#include <string>
#include <vector>

namespace rosbag_io::rosbag {

    // File stream for writing
    class FileStreamWriter {
    public:
        explicit FileStreamWriter(const std::string &filename) {
            file_.open(filename, std::ios::binary | std::ios::trunc);
            if (!file_.is_open()) {
                throw std::runtime_error("Failed to open bag file for writing: " + filename);
            }
        }

        ~FileStreamWriter() {
            if (file_.is_open()) {
                file_.close();
            }
        }

        void write(const void *data, size_t size) {
            file_.write(static_cast<const char *>(data), static_cast<std::streamsize>(size));
            if (!file_) {
                throw std::runtime_error("Failed to write to bag file");
            }
        }

        template<typename T>
        void write(const T &value) {
            file_.write(reinterpret_cast<const char *>(&value), sizeof(T));
            if (!file_) {
                throw std::runtime_error("Failed to write to bag file");
            }
        }

        void write(const std::string &str) {
            file_.write(str.data(), static_cast<std::streamsize>(str.size()));
            if (!file_) {
                throw std::runtime_error("Failed to write to bag file");
            }
        }

        void write(const std::vector<uint8_t> &data) {
            file_.write(reinterpret_cast<const char *>(data.data()), static_cast<std::streamsize>(data.size()));
            if (!file_) {
                throw std::runtime_error("Failed to write to bag file");
            }
        }

        uint64_t tell() {
            return static_cast<uint64_t>(file_.tellp());
        }

        void seek(uint64_t pos) {
            file_.seekp(static_cast<std::streamoff>(pos));
            if (!file_) {
                throw std::runtime_error("Failed to seek in bag file");
            }
        }

        void flush() {
            file_.flush();
        }

    private:
        std::ofstream file_;
    };

    // Helper functions for writing headers
    inline std::vector<uint8_t> serialize_header(const std::map<std::string, std::vector<uint8_t>> &fields) {
        std::vector<uint8_t> header;

        // First, collect all fields and calculate total length
        std::vector<uint8_t> fields_data;
        for (const auto &[name, value]: fields) {
            std::string field_str = name + "=";
            field_str.insert(field_str.end(), value.begin(), value.end());

            // Write field length (4 bytes little endian)
            uint32_t field_len = static_cast<uint32_t>(field_str.size());
            fields_data.push_back(static_cast<uint8_t>(field_len & 0xFF));
            fields_data.push_back(static_cast<uint8_t>((field_len >> 8) & 0xFF));
            fields_data.push_back(static_cast<uint8_t>((field_len >> 16) & 0xFF));
            fields_data.push_back(static_cast<uint8_t>((field_len >> 24) & 0xFF));

            // Write field data
            fields_data.insert(fields_data.end(), field_str.begin(), field_str.end());
        }

        // Write header length (4 bytes little endian)
        uint32_t header_len = static_cast<uint32_t>(fields_data.size());
        header.push_back(static_cast<uint8_t>(header_len & 0xFF));
        header.push_back(static_cast<uint8_t>((header_len >> 8) & 0xFF));
        header.push_back(static_cast<uint8_t>((header_len >> 16) & 0xFF));
        header.push_back(static_cast<uint8_t>((header_len >> 24) & 0xFF));

        // Write fields data
        header.insert(header.end(), fields_data.begin(), fields_data.end());

        return header;
    }

    inline std::vector<uint8_t> serialize_time(uint32_t sec, uint32_t nsec) {
        std::vector<uint8_t> data;
        data.push_back(static_cast<uint8_t>(sec & 0xFF));
        data.push_back(static_cast<uint8_t>((sec >> 8) & 0xFF));
        data.push_back(static_cast<uint8_t>((sec >> 16) & 0xFF));
        data.push_back(static_cast<uint8_t>((sec >> 24) & 0xFF));
        data.push_back(static_cast<uint8_t>(nsec & 0xFF));
        data.push_back(static_cast<uint8_t>((nsec >> 8) & 0xFF));
        data.push_back(static_cast<uint8_t>((nsec >> 16) & 0xFF));
        data.push_back(static_cast<uint8_t>((nsec >> 24) & 0xFF));
        return data;
    }

    // BagWriter class
    class BagWriter {
    public:
        explicit BagWriter(const std::string &filename) : stream_(filename) {
            stream_.write(BAG_VERSION, BAG_HEADER_LENGTH);
            bag_header_pos_ = stream_.tell();
            write_bag_header(0, 0);
        }

        ~BagWriter() {
            try {
                close();
            } catch (...) {
                // Ignore exceptions on close
            }
        }

        // Create a connection for a topic
        uint32_t create_connection(const std::string &topic, const std::string &type,
                                   const std::string &md5sum = "", const std::string &msg_def = "") {
            Connection conn;
            conn.conn_id = ++conn_count_;
            conn.topic = topic;
            conn.type = type;
            conn.md5sum = md5sum.empty() ? "d41d8cd98f00b204e9800998ecf8427e" : md5sum;// default MD5 of empty string
            conn.msg_def = msg_def;
            conn.callerid = "/rosbag_writer";
            conn.latching = false;

            connections_[conn.conn_id] = conn;
            topic_to_conn_[topic] = conn.conn_id;

            return conn.conn_id;
        }

        // Write a single message
        void write_message(uint32_t conn_id, uint32_t sec, uint32_t nsec, const std::vector<uint8_t> &data) {
            auto it = connections_.find(conn_id);
            if (it == connections_.end()) {
                throw std::runtime_error("Unknown connection ID: " + std::to_string(conn_id));
            }

            const uint32_t offset = static_cast<uint32_t>(chunk_data_.size());
            std::map<std::string, std::vector<uint8_t>> header_fields;
            header_fields["op"] = {static_cast<uint8_t>(OP_MSGDATA)};
            header_fields["conn"] = {
                    static_cast<uint8_t>(conn_id & 0xFF),
                    static_cast<uint8_t>((conn_id >> 8) & 0xFF),
                    static_cast<uint8_t>((conn_id >> 16) & 0xFF),
                    static_cast<uint8_t>((conn_id >> 24) & 0xFF)};
            header_fields["time"] = serialize_time(sec, nsec);

            auto header_data = serialize_header(header_fields);
            chunk_data_.insert(chunk_data_.end(), header_data.begin(), header_data.end());

            uint32_t data_len = static_cast<uint32_t>(data.size());
            append_uint32(chunk_data_, data_len);
            chunk_data_.insert(chunk_data_.end(), data.begin(), data.end());

            indexes_[conn_id].push_back({static_cast<uint64_t>(sec) * 1000000000ULL + nsec,
                                         0,
                                         offset});
            connection_counts_[conn_id]++;

            message_count_++;
            if (!has_message_) {
                first_time_ = static_cast<uint64_t>(sec) * 1000000000ULL + nsec;
                has_message_ = true;
            }
            last_time_ = static_cast<uint64_t>(sec) * 1000000000ULL + nsec;
        }

        // Write a message using topic name directly (slower but easier)
        void write_message(const std::string &topic, uint32_t sec, uint32_t nsec, const std::vector<uint8_t> &data,
                           const std::string &type = "unknown") {
            uint32_t conn_id = 0;

            // Find existing connection or create a new one
            auto it = topic_to_conn_.find(topic);
            if (it == topic_to_conn_.end()) {
                conn_id = create_connection(topic, type);
                topic_to_conn_[topic] = conn_id;
            } else {
                conn_id = it->second;
            }

            write_message(conn_id, sec, nsec, data);
        }

        // Get connection count
        uint32_t connection_count() const {
            return conn_count_;
        }

        // Get message count
        uint64_t message_count() const {
            return message_count_;
        }

        // Get time range
        std::pair<uint64_t, uint64_t> time_range() const {
            return {first_time_, last_time_};
        }

        // Finalize and close the bag file
        void close() {
            if (closed_) {
                return;
            }

            uint64_t chunk_pos = 0;
            if (!chunk_data_.empty()) {
                chunk_pos = stream_.tell();
                write_chunk();
                for (const auto &[connection_id, indexes]: indexes_) {
                    write_index(connection_id, indexes);
                }
                chunk_count_ = 1;
            }

            const uint64_t index_pos = stream_.tell();
            for (const auto &[id, connection]: connections_) {
                write_connection(connection);
            }
            if (chunk_count_ != 0) {
                write_chunk_info(chunk_pos);
            }

            const uint64_t end_pos = stream_.tell();
            stream_.seek(bag_header_pos_);
            write_bag_header(index_pos, chunk_count_);
            stream_.seek(end_pos);

            stream_.flush();
            closed_ = true;
        }

    private:
        static std::vector<uint8_t> uint32_bytes(uint32_t value) {
            return {static_cast<uint8_t>(value),
                    static_cast<uint8_t>(value >> 8),
                    static_cast<uint8_t>(value >> 16),
                    static_cast<uint8_t>(value >> 24)};
        }

        static std::vector<uint8_t> uint64_bytes(uint64_t value) {
            std::vector<uint8_t> result(8);
            for (size_t index = 0; index < result.size(); ++index) {
                result[index] = static_cast<uint8_t>(value >> (index * 8));
            }
            return result;
        }

        static void append_uint32(std::vector<uint8_t> &output, uint32_t value) {
            const std::vector<uint8_t> bytes = uint32_bytes(value);
            output.insert(output.end(), bytes.begin(), bytes.end());
        }

        void write_record(const std::map<std::string, std::vector<uint8_t>> &fields,
                          const std::vector<uint8_t> &data) {
            const std::vector<uint8_t> header = serialize_header(fields);
            stream_.write(header);
            const std::vector<uint8_t> data_length =
                    uint32_bytes(static_cast<uint32_t>(data.size()));
            stream_.write(data_length);
            stream_.write(data);
        }

        void write_bag_header(uint64_t index_pos, uint32_t chunk_count) {
            write_record({{"op", {static_cast<uint8_t>(OP_BAGHEADER)}},
                          {"index_pos", uint64_bytes(index_pos)},
                          {"conn_count", uint32_bytes(conn_count_)},
                          {"chunk_count", uint32_bytes(chunk_count)}},
                         {});
        }

        void write_chunk() {
            write_record({{"op", {static_cast<uint8_t>(OP_CHUNK)}},
                          {"compression", {'n', 'o', 'n', 'e'}},
                          {"size", uint32_bytes(static_cast<uint32_t>(chunk_data_.size()))}},
                         chunk_data_);
        }

        void write_index(uint32_t connection_id,
                         const std::vector<IndexData> &indexes) {
            std::vector<uint8_t> data;
            data.reserve(indexes.size() * 12);
            for (const IndexData &index: indexes) {
                append_uint32(data,
                              static_cast<uint32_t>(index.time / 1000000000ULL));
                append_uint32(data,
                              static_cast<uint32_t>(index.time % 1000000000ULL));
                append_uint32(data, index.offset);
            }
            write_record({{"op", {static_cast<uint8_t>(OP_IDXDATA)}},
                          {"ver", uint32_bytes(1)},
                          {"conn", uint32_bytes(connection_id)},
                          {"count", uint32_bytes(static_cast<uint32_t>(indexes.size()))}},
                         data);
        }

        void write_chunk_info(uint64_t chunk_pos) {
            std::vector<uint8_t> data;
            data.reserve(connection_counts_.size() * 8);
            for (const auto &[connection_id, count]: connection_counts_) {
                append_uint32(data, connection_id);
                append_uint32(data, count);
            }
            write_record({{"op", {static_cast<uint8_t>(OP_CHUNK_INFO)}},
                          {"ver", uint32_bytes(1)},
                          {"chunk_pos", uint64_bytes(chunk_pos)},
                          {"start_time", serialize_time(
                                                 static_cast<uint32_t>(first_time_ /
                                                                       1000000000ULL),
                                                 static_cast<uint32_t>(first_time_ %
                                                                       1000000000ULL))},
                          {"end_time", serialize_time(
                                               static_cast<uint32_t>(last_time_ /
                                                                     1000000000ULL),
                                               static_cast<uint32_t>(last_time_ %
                                                                     1000000000ULL))},
                          {"count", uint32_bytes(
                                            static_cast<uint32_t>(connection_counts_.size()))}},
                         data);
        }

        void write_connection(const Connection &conn) {
            // Write connection header (first header)
            std::map<std::string, std::vector<uint8_t>> header_fields;
            header_fields["op"] = {static_cast<uint8_t>(OP_CONNECTION)};
            header_fields["conn"] = {
                    static_cast<uint8_t>(conn.conn_id & 0xFF),
                    static_cast<uint8_t>((conn.conn_id >> 8) & 0xFF),
                    static_cast<uint8_t>((conn.conn_id >> 16) & 0xFF),
                    static_cast<uint8_t>((conn.conn_id >> 24) & 0xFF)};

            auto header_data = serialize_header(header_fields);
            stream_.write(header_data.data(), header_data.size());

            // Write connection details (second header)
            std::map<std::string, std::vector<uint8_t>> conn_fields;
            conn_fields["topic"] = std::vector<uint8_t>(conn.topic.begin(), conn.topic.end());
            conn_fields["type"] = std::vector<uint8_t>(conn.type.begin(), conn.type.end());
            conn_fields["md5sum"] = std::vector<uint8_t>(conn.md5sum.begin(), conn.md5sum.end());
            conn_fields["message_definition"] = std::vector<uint8_t>(conn.msg_def.begin(), conn.msg_def.end());
            conn_fields["callerid"] = std::vector<uint8_t>(conn.callerid.begin(), conn.callerid.end());
            conn_fields["latching"] = conn.latching ? std::vector<uint8_t>{'1'} : std::vector<uint8_t>{'0'};

            auto conn_data = serialize_header(conn_fields);
            stream_.write(conn_data.data(), conn_data.size());
        }

        FileStreamWriter stream_;
        bool closed_ = false;
        bool has_message_ = false;
        uint64_t bag_header_pos_ = 0;
        uint32_t conn_count_ = 0;
        uint32_t chunk_count_ = 0;
        uint64_t message_count_ = 0;
        uint64_t first_time_ = 0;
        uint64_t last_time_ = 0;

        std::map<uint32_t, Connection> connections_;
        std::map<std::string, uint32_t> topic_to_conn_;
        std::map<uint32_t, std::vector<IndexData>> indexes_;
        std::map<uint32_t, uint32_t> connection_counts_;
        std::vector<uint8_t> chunk_data_;
    };

    // Convenience function to create and write a simple bag
    inline void write_bag_example(const std::string &filename,
                                  const std::vector<MessageInfo> &messages,
                                  const std::map<std::string, std::string> &topic_types) {
        BagWriter writer(filename);

        // Create connections for each topic type
        std::map<std::string, uint32_t> topic_conn_map;
        for (const auto &[topic, type]: topic_types) {
            topic_conn_map[topic] = writer.create_connection(topic, type);
        }

        // Write all messages
        for (const auto &msg: messages) {
            auto it = topic_conn_map.find(msg.topic);
            if (it == topic_conn_map.end()) {
                // Create connection for unknown topic type
                std::string type = msg.msg_type.empty() ? "unknown/msg/Unknown" : msg.msg_type;
                it = topic_conn_map.emplace(msg.topic, writer.create_connection(msg.topic, type)).first;
            }

            writer.write_message(it->second, msg.sec, msg.nsec, msg.data);
        }

        writer.close();
    }

}// namespace rosbag_io::rosbag
