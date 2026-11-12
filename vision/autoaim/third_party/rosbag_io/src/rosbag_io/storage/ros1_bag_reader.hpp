/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace rosbag_io::rosbag {

    // Constants for bag file format
    constexpr uint32_t BAG_HEADER_LENGTH = 13;
    constexpr const char BAG_VERSION[] = "#ROSBAG V2.0\n";
    constexpr uint8_t OP_BAGHEADER = 3;
    constexpr uint8_t OP_MSGDATA = 2;
    constexpr uint8_t OP_IDXDATA = 4;
    constexpr uint8_t OP_CHUNK = 5;
    constexpr uint8_t OP_CHUNK_INFO = 6;
    constexpr uint8_t OP_CONNECTION = 7;

    // Bag header structure
    struct BagHeader {
        std::string version;
        uint64_t index_pos;
        uint32_t conn_count;
        uint32_t chunk_count;

        BagHeader() : index_pos(0), conn_count(0), chunk_count(0) {}
    };

    // Connection record - describes a topic
    struct Connection {
        uint32_t conn_id;
        std::string topic;
        std::string md5sum;
        std::string type;
        std::string msg_def;
        std::string callerid;
        bool latching;

        Connection() : conn_id(0), latching(false) {}
    };

    // Chunk info
    struct ChunkInfo {
        uint64_t pos;
        uint64_t start_time;
        uint64_t end_time;
        std::map<uint32_t, uint32_t> connection_counts;
    };

    // Chunk metadata
    struct Chunk {
        uint32_t datasize;
        uint64_t datapos;
        std::string compression;

        Chunk() : datasize(0), datapos(0) {}
    };

    // Index data
    struct IndexData {
        uint64_t time;
        uint64_t chunk_pos;
        uint32_t offset;

        IndexData() : time(0), chunk_pos(0), offset(0) {}
        IndexData(uint64_t t, uint64_t cp, uint32_t o) : time(t), chunk_pos(cp), offset(o) {}

        bool operator<(const IndexData &other) const {
            return time < other.time;
        }
    };

    // Message data structure
    struct MessageInfo {
        std::string topic;
        uint32_t sec;
        uint32_t nsec;
        std::vector<uint8_t> data;
        std::string msg_type;
    };

    // Stream helper for reading from file
    class FileStream {
    public:
        explicit FileStream(const std::string &filename) {
            file_.open(filename, std::ios::binary);
            if (!file_.is_open()) {
                throw std::runtime_error("Failed to open bag file: " + filename);
            }
        }

        ~FileStream() {
            if (file_.is_open()) {
                file_.close();
            }
        }

        void read(void *data, size_t size) {
            file_.read(reinterpret_cast<char *>(data), static_cast<std::streamsize>(size));
            if (!file_) {
                throw std::runtime_error("Failed to read from bag file");
            }
        }

        void seek(uint64_t pos) {
            file_.seekg(static_cast<std::streamoff>(pos));
            if (!file_) {
                throw std::runtime_error("Failed to seek in bag file");
            }
        }

        uint64_t tell() {
            return static_cast<uint64_t>(file_.tellg());
        }

        bool eof() {
            return file_.eof();
        }

        uint64_t size() {
            auto pos = file_.tellg();
            file_.seekg(0, std::ios::end);
            auto s = static_cast<uint64_t>(file_.tellg());
            file_.seekg(pos);
            return s;
        }

    private:
        std::ifstream file_;
    };

    // Memory stream for reading from decompressed data
    class MemoryStream {
    public:
        explicit MemoryStream(const std::vector<uint8_t> &data) : data_(data), pos_(0) {}

        void read(void *out_data, size_t size) {
            if (pos_ + size > data_.size()) {
                throw std::runtime_error("MemoryStream: read beyond buffer");
            }
            std::memcpy(out_data, data_.data() + pos_, size);
            pos_ += size;
        }

        void seek(size_t pos) {
            if (pos > data_.size()) {
                throw std::runtime_error("MemoryStream: seek beyond buffer");
            }
            pos_ = pos;
        }

        size_t tell() const {
            return pos_;
        }

        bool eof() const {
            return pos_ >= data_.size();
        }

        size_t size() const {
            return data_.size();
        }

    private:
        const std::vector<uint8_t> &data_;
        size_t pos_;
    };

    // Little endian helpers - template for stream types
    template<typename Stream>
    inline uint8_t read_uint8(Stream &stream) {
        uint8_t v;
        stream.read(&v, 1);
        return v;
    }

    template<typename Stream>
    inline uint32_t read_uint32(Stream &stream) {
        uint8_t bytes[4];
        stream.read(bytes, 4);
        return static_cast<uint32_t>(bytes[0]) |
               (static_cast<uint32_t>(bytes[1]) << 8) |
               (static_cast<uint32_t>(bytes[2]) << 16) |
               (static_cast<uint32_t>(bytes[3]) << 24);
    }

    template<typename Stream>
    inline uint64_t read_uint64(Stream &stream) {
        uint8_t bytes[8];
        stream.read(bytes, 8);
        return static_cast<uint64_t>(bytes[0]) |
               (static_cast<uint64_t>(bytes[1]) << 8) |
               (static_cast<uint64_t>(bytes[2]) << 16) |
               (static_cast<uint64_t>(bytes[3]) << 24) |
               (static_cast<uint64_t>(bytes[4]) << 32) |
               (static_cast<uint64_t>(bytes[5]) << 40) |
               (static_cast<uint64_t>(bytes[6]) << 48) |
               (static_cast<uint64_t>(bytes[7]) << 56);
    }

    inline std::vector<uint8_t> read_bytes(FileStream &stream, size_t size) {
        std::vector<uint8_t> result(size);
        stream.read(result.data(), size);
        return result;
    }

    // Deserialize time value (sec + nsec)
    inline uint64_t deserialize_time(const std::vector<uint8_t> &val) {
        if (val.size() < 8) return 0;
        uint32_t sec = static_cast<uint32_t>(val[0]) |
                       (static_cast<uint32_t>(val[1]) << 8) |
                       (static_cast<uint32_t>(val[2]) << 16) |
                       (static_cast<uint32_t>(val[3]) << 24);
        uint32_t nsec = static_cast<uint32_t>(val[4]) |
                        (static_cast<uint32_t>(val[5]) << 8) |
                        (static_cast<uint32_t>(val[6]) << 16) |
                        (static_cast<uint32_t>(val[7]) << 24);
        return static_cast<uint64_t>(sec) * 1000000000ULL + nsec;
    }

    // Map to store header fields - stores raw bytes for values
    struct HeaderFields {
        std::map<std::string, std::vector<uint8_t>> fields;

        HeaderFields() = default;

        void add(const std::string &name, const std::vector<uint8_t> &value) {
            fields[name] = value;
        }

        std::string get_string(const std::string &name) const {
            auto it = fields.find(name);
            if (it != fields.end()) {
                const auto &bytes = it->second;
                return std::string(bytes.begin(), bytes.end());
            }
            return "";
        }

        uint8_t get_uint8(const std::string &name) const {
            auto it = fields.find(name);
            if (it != fields.end() && !it->second.empty()) {
                return it->second[0];
            }
            return 0;
        }

        uint32_t get_uint32(const std::string &name) const {
            auto it = fields.find(name);
            if (it != fields.end()) {
                const auto &bytes = it->second;
                if (bytes.size() >= 4) {
                    return static_cast<uint32_t>(bytes[0]) |
                           (static_cast<uint32_t>(bytes[1]) << 8) |
                           (static_cast<uint32_t>(bytes[2]) << 16) |
                           (static_cast<uint32_t>(bytes[3]) << 24);
                }
            }
            return 0;
        }

        uint64_t get_uint64(const std::string &name) const {
            auto it = fields.find(name);
            if (it != fields.end()) {
                const auto &bytes = it->second;
                if (bytes.size() >= 8) {
                    return static_cast<uint64_t>(bytes[0]) |
                           (static_cast<uint64_t>(bytes[1]) << 8) |
                           (static_cast<uint64_t>(bytes[2]) << 16) |
                           (static_cast<uint64_t>(bytes[3]) << 24) |
                           (static_cast<uint64_t>(bytes[4]) << 32) |
                           (static_cast<uint64_t>(bytes[5]) << 40) |
                           (static_cast<uint64_t>(bytes[6]) << 48) |
                           (static_cast<uint64_t>(bytes[7]) << 56);
                }
            }
            return 0;
        }

        uint64_t get_time(const std::string &name) const {
            auto it = fields.find(name);
            if (it != fields.end()) {
                return deserialize_time(it->second);
            }
            return 0;
        }

        bool contains(const std::string &name) const {
            return fields.contains(name);
        }
    };

    // Read a header from any stream type
    template<typename Stream>
    inline HeaderFields read_header(Stream &stream, uint8_t expect_op = 0) {
        HeaderFields result;

        // Read header length (4 bytes)
        uint32_t header_len = read_uint32(stream);

        // Read header data
        std::vector<uint8_t> header_data(header_len);
        stream.read(header_data.data(), header_len);

        // Parse header fields
        size_t pos = 0;
        while (pos < static_cast<size_t>(header_len)) {
            // Read field length (4 bytes)
            if (pos + 4 > static_cast<size_t>(header_len)) break;
            uint32_t field_len = header_data[pos] |
                                 (static_cast<uint32_t>(header_data[pos + 1]) << 8) |
                                 (static_cast<uint32_t>(header_data[pos + 2]) << 16) |
                                 (static_cast<uint32_t>(header_data[pos + 3]) << 24);
            pos += 4;

            if (pos + field_len > static_cast<size_t>(header_len)) break;

            // Parse name=value
            std::string field(header_data.begin() + pos, header_data.begin() + pos + field_len);
            size_t eq_pos = field.find('=');
            if (eq_pos != std::string::npos) {
                std::string name = field.substr(0, eq_pos);
                std::vector<uint8_t> value(field.begin() + eq_pos + 1, field.end());
                result.add(name, value);
            }

            pos += field_len;
        }

        if (expect_op != 0) {
            uint8_t have = result.get_uint8("op");
            if (expect_op != have) {
                throw std::runtime_error("Unexpected record type");
            }
        }

        return result;
    }

    // Normalize topic name
    inline std::string normalize(const std::string &name) {
        std::vector<std::string> parts;
        std::stringstream ss(name);
        std::string part;
        while (std::getline(ss, part, '/')) {
            if (!part.empty()) {
                parts.push_back(part);
            }
        }
        std::string result;
        if (!name.empty() && name[0] == '/') {
            result = "/";
        }
        for (size_t i = 0; i < parts.size(); ++i) {
            if (i > 0) result += "/";
            result += parts[i];
        }
        return result.empty() ? "/" : result;
    }

    // BagReader class
    class BagReader {
    public:
        explicit BagReader(const std::string &filename) : stream_(filename) {
            open();
        }

        ~BagReader() = default;

        const BagHeader &header() const { return header_; }

        const std::map<uint32_t, Connection> &connections() const { return connections_; }

        const std::vector<ChunkInfo> &chunk_infos() const { return chunk_infos_; }

        // Get all topics
        std::vector<std::string> get_topics() const {
            std::vector<std::string> topics;
            topics.reserve(connections_.size());
            for (const auto &[id, conn]: connections_) {
                topics.push_back(conn.topic);
            }
            return topics;
        }

        // Get connection ID by topic name
        uint32_t get_connection_id(const std::string &topic) const {
            for (const auto &[id, conn]: connections_) {
                if (conn.topic == topic) {
                    return id;
                }
            }
            return 0;
        }

        // Get message type by topic name
        std::string get_message_type(const std::string &topic) const {
            for (const auto &[id, conn]: connections_) {
                if (conn.topic == topic) {
                    return conn.type;
                }
            }
            return "";
        }

        uint64_t message_count() const {
            uint64_t result = 0;
            for (const auto &[connection_id, indexes]: indexes_) {
                static_cast<void>(connection_id);
                result += indexes.size();
            }
            return result;
        }

        std::optional<std::pair<uint64_t, uint64_t>> time_range() const {
            std::optional<uint64_t> first;
            std::optional<uint64_t> last;
            for (const auto &[connection_id, indexes]: indexes_) {
                static_cast<void>(connection_id);
                if (indexes.empty()) {
                    continue;
                }
                first = first ? std::min(*first, indexes.front().time)
                              : indexes.front().time;
                last = last ? std::max(*last, indexes.back().time)
                            : indexes.back().time;
            }
            if (!first) {
                return std::nullopt;
            }
            return std::pair{*first, *last};
        }

        void seek(uint64_t timestamp) {
            positions_.clear();
            for (const auto &[connection_id, indexes]: indexes_) {
                positions_[connection_id] = static_cast<size_t>(std::distance(
                        indexes.begin(),
                        std::lower_bound(indexes.begin(), indexes.end(), timestamp,
                                         [](const IndexData &index, uint64_t value) {
                                             return index.time < value;
                                         })));
            }
        }

        bool has_next() const {
            for (const auto &[connection_id, position]: positions_) {
                if (position < indexes_.at(connection_id).size()) {
                    return true;
                }
            }
            return false;
        }

        std::optional<MessageInfo> read_next_message() {
            std::optional<uint32_t> best_connection;
            for (const auto &[connection_id, position]: positions_) {
                const auto &indexes = indexes_.at(connection_id);
                if (position == indexes.size()) {
                    continue;
                }
                if (!best_connection) {
                    best_connection = connection_id;
                    continue;
                }
                const IndexData &candidate = indexes[position];
                const size_t best_position = positions_.at(*best_connection);
                const IndexData &best = indexes_.at(*best_connection)[best_position];
                if (std::tie(candidate.time, candidate.chunk_pos, candidate.offset,
                             connection_id) <
                    std::tie(best.time, best.chunk_pos, best.offset,
                             *best_connection)) {
                    best_connection = connection_id;
                }
            }
            if (!best_connection) {
                return std::nullopt;
            }
            size_t &position = positions_.at(*best_connection);
            const IndexData &index = indexes_.at(*best_connection)[position++];
            return read_indexed_message(*best_connection, index);
        }

        std::optional<MessageInfo> read_first_message(const std::string &topic) {
            const auto connection = std::find_if(
                    connections_.begin(), connections_.end(),
                    [&topic](const auto &entry) { return entry.second.topic == topic; });
            if (connection == connections_.end()) {
                throw std::invalid_argument("ROS1 bag topic not found: " + topic);
            }
            const auto indexes = indexes_.find(connection->first);
            if (indexes == indexes_.end() || indexes->second.empty()) {
                return std::nullopt;
            }
            return read_indexed_message(connection->first, indexes->second.front());
        }

        // Read all messages as MessageInfo
        std::vector<MessageInfo> read_all_messages(const std::string &topic) {
            std::vector<MessageInfo> result;
            uint32_t target_conn_id = 0;
            bool connection_found = false;
            for (const auto &[id, connection]: connections_) {
                if (connection.topic == topic) {
                    target_conn_id = id;
                    connection_found = true;
                    break;
                }
            }
            if (!connection_found) {
                throw std::invalid_argument("ROS1 bag topic not found: " + topic);
            }

            // Get indexes for this connection
            auto it = indexes_.find(target_conn_id);
            if (it == indexes_.end()) {
                return result;
            }
            const auto &indexes = it->second;

            for (const auto &index: indexes) {
                result.push_back(read_indexed_message(target_conn_id, index));
            }

            return result;
        }

    private:
        void open() {
            // Read version line
            char version[BAG_HEADER_LENGTH];
            stream_.read(version, BAG_HEADER_LENGTH);
            header_.version = std::string(version, BAG_HEADER_LENGTH);

            if (header_.version != BAG_VERSION) {
                throw std::runtime_error("Unsupported bag version: " + header_.version);
            }

            // Read bag header
            auto header = read_header(stream_, OP_BAGHEADER);
            header_.index_pos = header.get_uint64("index_pos");
            header_.conn_count = header.get_uint32("conn_count");
            header_.chunk_count = header.get_uint32("chunk_count");

            // Check for encryption
            if (header.contains("encryptor")) {
                std::string encryptor = header.get_string("encryptor");
                if (!encryptor.empty()) {
                    throw std::runtime_error("Bag encryption not supported");
                }
            }

            if (header_.index_pos == 0) {
                throw std::runtime_error("Bag is not indexed");
            }

            // Seek to index position
            stream_.seek(header_.index_pos);

            // Read connections
            for (uint32_t i = 0; i < header_.conn_count; ++i) {
                read_connection();
            }

            // Read chunk infos
            for (uint32_t i = 0; i < header_.chunk_count; ++i) {
                read_chunk_info();
            }

            // Read chunks and index data
            std::map<uint32_t, std::vector<IndexData>> temp_indexes;
            for (const auto &chunk_info: chunk_infos_) {
                stream_.seek(chunk_info.pos);
                chunks_[chunk_info.pos] = read_chunk();

                for (size_t i = 0; i < chunk_info.connection_counts.size(); ++i) {
                    read_index_data(chunk_info.pos, temp_indexes);
                }
            }

            // Sort indexes
            for (auto &[conn_id, index_list]: temp_indexes) {
                if (!std::is_sorted(index_list.begin(), index_list.end())) {
                    std::sort(index_list.begin(), index_list.end());
                }
                indexes_[conn_id] = std::move(index_list);
            }
            seek(0);
        }

        MessageInfo read_indexed_message(uint32_t target_conn_id,
                                         const IndexData &index) {
            load_chunk(index.chunk_pos);
            MemoryStream chunk_stream(cached_chunk_data_);
            chunk_stream.seek(index.offset);

            HeaderFields header;
            uint8_t op = 0;
            while (true) {
                header = read_header(chunk_stream);
                op = header.get_uint8("op");
                if (op != OP_CONNECTION) {
                    break;
                }
                const uint32_t data_len = read_uint32(chunk_stream);
                chunk_stream.seek(chunk_stream.tell() + data_len);
            }
            if (op != OP_MSGDATA) {
                throw std::runtime_error(
                        "ROS1 bag index does not reference message data");
            }
            if (header.get_uint32("conn") != target_conn_id) {
                throw std::runtime_error(
                        "ROS1 bag index references the wrong connection");
            }

            const uint64_t time = header.get_time("time");
            const uint32_t data_len = read_uint32(chunk_stream);
            std::vector<uint8_t> data(data_len);
            chunk_stream.read(data.data(), data.size());
            const Connection &connection = connections_.at(target_conn_id);
            return MessageInfo{.topic = connection.topic,
                               .sec = static_cast<uint32_t>(time / 1000000000ULL),
                               .nsec = static_cast<uint32_t>(time % 1000000000ULL),
                               .data = std::move(data),
                               .msg_type = connection.type};
        }

        void load_chunk(uint64_t chunk_pos) {
            if (cached_chunk_pos_ == chunk_pos) {
                return;
            }
            const auto chunk = chunks_.find(chunk_pos);
            if (chunk == chunks_.end()) {
                throw std::runtime_error("ROS1 bag index references a missing chunk");
            }
            if (chunk->second.compression != "none") {
                throw std::runtime_error("unsupported ROS1 chunk compression: " +
                                         chunk->second.compression);
            }
            stream_.seek(chunk->second.datapos);
            cached_chunk_data_.resize(chunk->second.datasize);
            stream_.read(cached_chunk_data_.data(), cached_chunk_data_.size());
            cached_chunk_pos_ = chunk_pos;
        }

        void read_connection() {
            auto conn_header = read_header(stream_, OP_CONNECTION);
            uint32_t conn_id = conn_header.get_uint32("conn");

            // Read connection header (second header with type/md5sum)
            auto type_header = read_header(stream_);

            Connection conn;
            conn.conn_id = conn_id;
            conn.topic = normalize(type_header.get_string("topic"));
            conn.type = type_header.get_string("type");
            conn.md5sum = type_header.get_string("md5sum");
            conn.msg_def = type_header.get_string("message_definition");

            if (type_header.contains("callerid")) {
                conn.callerid = type_header.get_string("callerid");
            }
            if (type_header.contains("latching")) {
                std::string latching_str = type_header.get_string("latching");
                conn.latching = (latching_str == "1");
            }

            connections_[conn_id] = conn;
        }

        void read_chunk_info() {
            auto chunk_info_header = read_header(stream_, OP_CHUNK_INFO);

            uint32_t ver = chunk_info_header.get_uint32("ver");
            if (ver != 1) {
                throw std::runtime_error("Unsupported CHUNK_INFO version");
            }

            ChunkInfo info;
            info.pos = chunk_info_header.get_uint64("chunk_pos");
            uint32_t count = chunk_info_header.get_uint32("count");
            info.start_time = count ? chunk_info_header.get_time("start_time") : (1ULL << 63) - 1;
            info.end_time = count ? chunk_info_header.get_time("end_time") + 1 : 0;

            // Skip 4 bytes
            uint32_t dummy = read_uint32(stream_);
            (void) dummy;

            for (uint32_t j = 0; j < count; ++j) {
                uint32_t conn_id = read_uint32(stream_);
                uint32_t msg_count = read_uint32(stream_);
                info.connection_counts[conn_id] = msg_count;
            }

            chunk_infos_.push_back(info);
        }

        Chunk read_chunk() {
            auto chunk_header = read_header(stream_, OP_CHUNK);
            Chunk chunk;
            chunk.compression = chunk_header.get_string("compression");
            chunk.datasize = read_uint32(stream_);
            chunk.datapos = stream_.tell();
            // Skip the chunk data for now
            stream_.seek(chunk.datapos + chunk.datasize);
            return chunk;
        }

        void read_index_data(uint64_t chunk_pos, std::map<uint32_t, std::vector<IndexData>> &indexes) {
            // Read IDXDATA header
            auto header = read_header(stream_, OP_IDXDATA);

            uint32_t ver = header.get_uint32("ver");
            if (ver != 1) {
                throw std::runtime_error("Unsupported IDXDATA version");
            }

            uint32_t conn_id = header.get_uint32("conn");
            uint32_t count = header.get_uint32("count");

            // Skip data length
            uint32_t data_len = read_uint32(stream_);
            (void) data_len;

            // Read index entries
            auto &index_list = indexes[conn_id];
            for (uint32_t i = 0; i < count; ++i) {
                uint32_t sec = read_uint32(stream_);
                uint32_t nsec = read_uint32(stream_);
                uint32_t offset = read_uint32(stream_);
                uint64_t time = static_cast<uint64_t>(sec) * 1000000000ULL + nsec;
                index_list.emplace_back(time, chunk_pos, offset);
            }
        }

        FileStream stream_;
        BagHeader header_;
        std::map<uint32_t, Connection> connections_;
        std::vector<ChunkInfo> chunk_infos_;
        std::map<uint64_t, Chunk> chunks_;
        std::map<uint32_t, std::vector<IndexData>> indexes_;
        std::map<uint32_t, size_t> positions_;
        std::optional<uint64_t> cached_chunk_pos_;
        std::vector<uint8_t> cached_chunk_data_;
    };

    // Convenience function to get all topics in a bag file
    inline std::vector<std::string> get_bag_topics(const std::string &bag_file) {
        BagReader reader(bag_file);
        return reader.get_topics();
    }

}// namespace rosbag_io::rosbag
