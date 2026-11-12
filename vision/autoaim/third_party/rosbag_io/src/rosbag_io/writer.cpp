/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/writer.hpp"

#include "rosbag_io/storage/ros1_bag_writer.hpp"
#include "rosbag_io/storage/sqlite_storage.hpp"
#include <algorithm>
#include <cctype>
#include <filesystem>
#include <limits>
#include <mcap/writer.hpp>
#include <stdexcept>
#include <unordered_map>

namespace rosbag_io {

    namespace {

        BagFormat output_format(const std::string &path, BagFormat requested) {
            if (requested != BagFormat::Auto) {
                return requested;
            }
            std::string extension =
                    std::filesystem::path(path).extension().string();
            std::transform(extension.begin(), extension.end(), extension.begin(),
                           [](unsigned char character) {
                               return static_cast<char>(std::tolower(character));
                           });
            if (extension == ".bag") {
                return BagFormat::Ros1Bag;
            }
            if (extension == ".db" || extension == ".db3" ||
                extension == ".sqlite" || extension == ".sqlite3") {
                return BagFormat::Ros2Sqlite;
            }
            if (extension == ".mcap") {
                return BagFormat::Mcap;
            }
            throw std::invalid_argument(
                    "cannot infer output rosbag format from path: " + path);
        }

        class Backend {
        public:
            virtual ~Backend() = default;
            [[nodiscard]] virtual BagFormat format() const = 0;
            virtual uint64_t add_topic(const TopicMetadata &topic) = 0;
            virtual void write(const SerializedMessage &message) = 0;
            virtual void close() = 0;
        };

        class SqliteBackend final : public Backend {
        public:
            explicit SqliteBackend(const std::string &path) {
                std::error_code error;
                std::filesystem::remove(path, error);
                if (error) {
                    throw std::runtime_error(
                            "failed to replace SQLite rosbag: " + error.message());
                }
                if (!storage_.create(path)) {
                    throw std::runtime_error("failed to create SQLite rosbag: " + path);
                }
            }

            BagFormat format() const override { return BagFormat::Ros2Sqlite; }

            uint64_t add_topic(const TopicMetadata &topic) override {
                const int64_t id = storage_.create_topic(
                        topic.name, topic.type,
                        topic.serialization_format.empty() ? "cdr"
                                                           : topic.serialization_format,
                        topic.type_description_hash, topic.offered_qos_profiles);
                if (id <= 0) {
                    throw std::runtime_error("failed to create SQLite topic: " +
                                             topic.name);
                }
                topic_ids_[topic.name] = id;
                if (!topic.schema_data.empty()) {
                    const int64_t definition_id = storage_.create_message_definition(
                            topic.type,
                            topic.schema_encoding.empty() ? "ros2msg"
                                                          : topic.schema_encoding,
                            topic.schema_data, topic.type_description_hash);
                    if (definition_id <= 0) {
                        throw std::runtime_error(
                                "failed to create SQLite message definition: " +
                                topic.type);
                    }
                }
                return static_cast<uint64_t>(id);
            }

            void write(const SerializedMessage &message) override {
                const auto iterator = topic_ids_.find(message.topic_name);
                if (iterator == topic_ids_.end()) {
                    throw std::invalid_argument("unknown topic: " + message.topic_name);
                }
                if (message.receive_timestamp >
                    static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) {
                    throw std::overflow_error("SQLite timestamp exceeds int64 range");
                }
                if (storage_.write_message(
                            iterator->second,
                            static_cast<int64_t>(message.receive_timestamp),
                            message.data) <= 0) {
                    throw std::runtime_error("failed to write SQLite message");
                }
            }

            void close() override { storage_.close(); }

        private:
            rosbag_io::storage::SqliteStorage storage_;
            std::unordered_map<std::string, int64_t> topic_ids_;
        };

        class McapBackend final : public Backend {
        public:
            McapBackend(const std::string &path, const WriterOptions &options) {
                mcap::McapWriterOptions mcap_options(
                        options.profile.empty() ? "ros2" : options.profile);
                mcap_options.chunkSize = options.chunk_size;
                switch (options.compression) {
                    case Compression::None:
                        mcap_options.compression = mcap::Compression::None;
                        break;
                    case Compression::Zstd:
                        mcap_options.compression = mcap::Compression::Zstd;
                        break;
                    case Compression::Lz4:
                        mcap_options.compression = mcap::Compression::Lz4;
                        break;
                }
                const mcap::Status status = writer_.open(path, mcap_options);
                if (!status.ok()) {
                    throw std::runtime_error("failed to create MCAP rosbag: " +
                                             status.message);
                }
            }

            ~McapBackend() override {
                if (!closed_) {
                    writer_.terminate();
                }
            }

            BagFormat format() const override { return BagFormat::Mcap; }

            uint64_t add_topic(const TopicMetadata &topic) override {
                mcap::Schema schema(topic.type,
                                    topic.schema_encoding.empty() ? "ros2msg"
                                                                  : topic.schema_encoding,
                                    topic.schema_data);
                writer_.addSchema(schema);
                mcap::KeyValueMap metadata;
                if (!topic.type.empty()) {
                    metadata["topic_type"] = topic.type;
                }
                if (!topic.type_description_hash.empty()) {
                    metadata["topic_type_hash"] = topic.type_description_hash;
                }
                if (!topic.offered_qos_profiles.empty()) {
                    metadata["offered_qos_profiles"] = topic.offered_qos_profiles;
                }
                mcap::Channel channel(
                        topic.name,
                        topic.serialization_format.empty() ? "cdr"
                                                           : topic.serialization_format,
                        schema.id, metadata);
                writer_.addChannel(channel);
                channel_ids_[topic.name] = channel.id;
                return channel.id;
            }

            void write(const SerializedMessage &message) override {
                const auto iterator = channel_ids_.find(message.topic_name);
                if (iterator == channel_ids_.end()) {
                    throw std::invalid_argument("unknown topic: " + message.topic_name);
                }
                mcap::Message output;
                output.channelId = iterator->second;
                output.sequence = message.sequence;
                output.logTime = message.receive_timestamp;
                output.publishTime = message.send_timestamp == 0
                                             ? message.receive_timestamp
                                             : message.send_timestamp;
                output.data = message.data.data();
                output.dataSize = message.data.size();
                const mcap::Status status = writer_.write(output);
                if (!status.ok()) {
                    throw std::runtime_error("failed to write MCAP message: " +
                                             status.message);
                }
            }

            void close() override {
                if (!closed_) {
                    writer_.close();
                    closed_ = true;
                }
            }

        private:
            mcap::McapWriter writer_;
            std::unordered_map<std::string, mcap::ChannelId> channel_ids_;
            bool closed_ = false;
        };

        class Ros1Backend final : public Backend {
        public:
            explicit Ros1Backend(const std::string &path) : writer_(path) {}

            BagFormat format() const override { return BagFormat::Ros1Bag; }

            uint64_t add_topic(const TopicMetadata &topic) override {
                const uint32_t id = writer_.create_connection(
                        topic.name, topic.type, topic.md5sum, topic.schema_data);
                connection_ids_[topic.name] = id;
                return id;
            }

            void write(const SerializedMessage &message) override {
                const auto iterator = connection_ids_.find(message.topic_name);
                if (iterator == connection_ids_.end()) {
                    throw std::invalid_argument("unknown topic: " + message.topic_name);
                }
                std::vector<uint8_t> data(message.data.size());
                std::transform(message.data.begin(), message.data.end(), data.begin(),
                               [](std::byte value) {
                                   return std::to_integer<uint8_t>(value);
                               });
                writer_.write_message(
                        iterator->second,
                        static_cast<uint32_t>(message.receive_timestamp /
                                              1'000'000'000ULL),
                        static_cast<uint32_t>(message.receive_timestamp %
                                              1'000'000'000ULL),
                        data);
            }

            void close() override { writer_.close(); }

        private:
            rosbag_io::rosbag::BagWriter writer_;
            std::unordered_map<std::string, uint32_t> connection_ids_;
        };

    }// namespace

    class Writer::Impl {
    public:
        Impl(const std::string &path, const WriterOptions &options) {
            switch (output_format(path, options.format)) {
                case BagFormat::Ros1Bag:
                    backend_ = std::make_unique<Ros1Backend>(path);
                    break;
                case BagFormat::Ros2Sqlite:
                    backend_ = std::make_unique<SqliteBackend>(path);
                    break;
                case BagFormat::Mcap:
                    backend_ = std::make_unique<McapBackend>(path, options);
                    break;
                case BagFormat::Auto:
                    throw std::logic_error("auto is not a concrete rosbag format");
            }
        }

        ~Impl() {
            if (!closed_) {
                try {
                    close();
                } catch (...) {
                }
            }
        }

        void close() {
            if (!closed_) {
                backend_->close();
                closed_ = true;
            }
        }

        std::unique_ptr<Backend> backend_;
        bool closed_ = false;
    };

    Writer::Writer(const std::string &path, WriterOptions options)
        : impl_(std::make_unique<Impl>(path, options)) {}
    Writer::~Writer() = default;
    Writer::Writer(Writer &&) noexcept = default;
    Writer &Writer::operator=(Writer &&) noexcept = default;
    uint64_t Writer::add_topic(const TopicMetadata &topic) {
        return impl_->backend_->add_topic(topic);
    }
    void Writer::write(const SerializedMessage &message) {
        impl_->backend_->write(message);
    }
    void Writer::close() { impl_->close(); }
    BagFormat Writer::format() const { return impl_->backend_->format(); }

}// namespace rosbag_io
