/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/reader.hpp"

#include "rosbag_io/storage/ros1_bag_reader.hpp"
#include "rosbag_io/storage/sqlite_storage.hpp"
#include <algorithm>
#include <array>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <mcap/reader.hpp>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <unordered_map>

namespace rosbag_io {

    namespace {

        BagFormat detect_format(const std::string &path) {
            std::ifstream input(path, std::ios::binary);
            if (!input) {
                throw std::runtime_error("failed to open rosbag: " + path);
            }
            std::array<char, 16> magic{};
            input.read(magic.data(), static_cast<std::streamsize>(magic.size()));
            const size_t size = static_cast<size_t>(input.gcount());
            constexpr std::array<unsigned char, 8> mcap_magic = {
                    0x89, 'M', 'C', 'A', 'P', '0', '\r', '\n'};
            if (size >= mcap_magic.size() &&
                std::equal(mcap_magic.begin(), mcap_magic.end(), magic.begin(),
                           [](unsigned char expected, char actual) {
                               return expected == static_cast<unsigned char>(actual);
                           })) {
                return BagFormat::Mcap;
            }
            constexpr char ros1_magic[] = "#ROSBAG V2.0\n";
            if (size >= sizeof(ros1_magic) - 1 &&
                std::memcmp(magic.data(), ros1_magic, sizeof(ros1_magic) - 1) == 0) {
                return BagFormat::Ros1Bag;
            }
            constexpr char sqlite_magic[] = "SQLite format 3";
            if (size >= sizeof(sqlite_magic) - 1 &&
                std::memcmp(magic.data(), sqlite_magic, sizeof(sqlite_magic) - 1) == 0) {
                return BagFormat::Ros2Sqlite;
            }
            throw std::runtime_error("unsupported rosbag format: " + path);
        }

        std::vector<std::byte> copy_bytes(const std::byte *data, size_t size) {
            if (size == 0) {
                return {};
            }
            if (data == nullptr) {
                throw std::runtime_error("rosbag message has a null payload");
            }
            return {data, data + size};
        }

        class Backend {
        public:
            virtual ~Backend() = default;
            [[nodiscard]] virtual BagFormat format() const = 0;
            [[nodiscard]] virtual const std::vector<TopicMetadata> &topics() const = 0;
            [[nodiscard]] virtual uint64_t message_count() const = 0;
            [[nodiscard]] virtual std::optional<std::pair<uint64_t, uint64_t>>
            time_range() const = 0;
            virtual std::optional<SerializedMessage> next() = 0;
            virtual std::optional<SerializedMessage>
            first(const std::string &topic) = 0;
            virtual void seek(uint64_t timestamp) = 0;
        };

        class SqliteBackend final : public Backend {
        public:
            explicit SqliteBackend(const std::string &path) {
                if (!storage_.open(path, rosbag_io::storage::SqliteStorage::OpenMode::ReadOnly)) {
                    throw std::runtime_error("failed to open SQLite rosbag: " + path);
                }
                std::unordered_map<std::string, rosbag_io::storage::MessageDefinition> definitions;
                for (const auto &definition: storage_.get_all_message_definitions()) {
                    definitions.emplace(definition.topic_type, definition);
                }
                for (const auto &topic: storage_.get_all_topics()) {
                    topic_names_.emplace(topic.id, topic.name);
                    TopicMetadata metadata{
                            .id = static_cast<uint64_t>(topic.id),
                            .name = topic.name,
                            .type = topic.type,
                            .serialization_format = topic.serialization_format,
                            .offered_qos_profiles = topic.offered_qos_profiles,
                            .type_description_hash = topic.type_description_hash,
                            .schema_encoding = "",
                            .schema_data = "",
                            .md5sum = ""};
                    if (const auto iterator = definitions.find(topic.type);
                        iterator != definitions.end()) {
                        metadata.schema_encoding = iterator->second.encoding;
                        metadata.schema_data =
                                iterator->second.encoded_message_definition;
                        if (metadata.type_description_hash.empty()) {
                            metadata.type_description_hash =
                                    iterator->second.type_description_hash;
                        }
                    }
                    topics_.push_back(std::move(metadata));
                }
                storage_.seek(std::numeric_limits<int64_t>::min());
            }

            BagFormat format() const override { return BagFormat::Ros2Sqlite; }
            const std::vector<TopicMetadata> &topics() const override { return topics_; }
            uint64_t message_count() const override {
                return static_cast<uint64_t>(storage_.get_message_count());
            }
            std::optional<std::pair<uint64_t, uint64_t>> time_range() const override {
                const auto range = storage_.get_time_range();
                if (!range) {
                    return std::nullopt;
                }
                return std::pair{static_cast<uint64_t>(range->first),
                                 static_cast<uint64_t>(range->second)};
            }

            std::optional<SerializedMessage> next() override {
                std::optional<rosbag_io::storage::MessageData> message =
                        storage_.read_next_message();
                if (!message) {
                    return std::nullopt;
                }
                return SerializedMessage{.topic_name = topic_names_.at(message->topic_id),
                                         .receive_timestamp =
                                                 static_cast<uint64_t>(message->timestamp),
                                         .send_timestamp =
                                                 static_cast<uint64_t>(message->timestamp),
                                         .data = std::move(message->data)};
            }

            std::optional<SerializedMessage>
            first(const std::string &topic) override {
                const auto topic_id = std::find_if(
                        topic_names_.begin(), topic_names_.end(),
                        [&topic](const auto &entry) { return entry.second == topic; });
                if (topic_id == topic_names_.end()) {
                    throw std::invalid_argument("SQLite topic not found: " + topic);
                }
                std::optional<rosbag_io::storage::MessageData> message =
                        storage_.read_first_message(topic_id->first);
                if (!message) {
                    return std::nullopt;
                }
                return SerializedMessage{.topic_name = topic,
                                         .receive_timestamp = static_cast<uint64_t>(
                                                 message->timestamp),
                                         .send_timestamp = static_cast<uint64_t>(
                                                 message->timestamp),
                                         .data = std::move(message->data)};
            }

            void seek(uint64_t timestamp) override {
                if (timestamp >
                    static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) {
                    storage_.seek(std::numeric_limits<int64_t>::max());
                } else {
                    storage_.seek(static_cast<int64_t>(timestamp));
                }
            }

        private:
            rosbag_io::storage::SqliteStorage storage_;
            std::vector<TopicMetadata> topics_;
            std::unordered_map<int64_t, std::string> topic_names_;
        };

        class McapBackend final : public Backend {
        public:
            explicit McapBackend(const std::string &path) : path_(path) {
                const mcap::Status open_status = reader_.open(path);
                if (!open_status.ok()) {
                    throw std::runtime_error("failed to open MCAP rosbag: " +
                                             open_status.message);
                }
                std::string summary_error;
                const mcap::Status summary_status = reader_.readSummary(
                        mcap::ReadSummaryMethod::AllowFallbackScan,
                        [&](const mcap::Status &status) { summary_error = status.message; });
                if (!summary_status.ok()) {
                    throw std::runtime_error("failed to read MCAP summary: " +
                                             (summary_error.empty() ? summary_status.message
                                                                    : summary_error));
                }
                for (const auto &[id, channel]: reader_.channels()) {
                    const mcap::SchemaPtr schema = reader_.schema(channel->schemaId);
                    TopicMetadata topic{.id = id,
                                        .name = channel->topic,
                                        .type = schema ? schema->name : "",
                                        .serialization_format = channel->messageEncoding,
                                        .offered_qos_profiles = "",
                                        .type_description_hash = "",
                                        .schema_encoding = schema ? schema->encoding : "",
                                        .schema_data = "",
                                        .md5sum = ""};
                    if (schema) {
                        topic.schema_data.assign(
                                reinterpret_cast<const char *>(schema->data.data()),
                                schema->data.size());
                    }
                    if (const auto iterator = channel->metadata.find("offered_qos_profiles");
                        iterator != channel->metadata.end()) {
                        topic.offered_qos_profiles = iterator->second;
                    }
                    if (const auto iterator = channel->metadata.find("topic_type_hash");
                        iterator != channel->metadata.end()) {
                        topic.type_description_hash = iterator->second;
                    }
                    if (topic.type.empty()) {
                        if (const auto iterator = channel->metadata.find("topic_type");
                            iterator != channel->metadata.end()) {
                            topic.type = iterator->second;
                        }
                    }
                    topics_.push_back(std::move(topic));
                }
                reset(0);
            }

            BagFormat format() const override { return BagFormat::Mcap; }
            const std::vector<TopicMetadata> &topics() const override { return topics_; }
            uint64_t message_count() const override {
                const std::optional<mcap::Statistics> &statistics = reader_.statistics();
                if (!statistics) {
                    return 0;
                }
                uint64_t channel_message_count = 0;
                for (const auto &[channel_id, count]:
                     statistics->channelMessageCounts) {
                    static_cast<void>(channel_id);
                    if (count > std::numeric_limits<uint64_t>::max() -
                                        channel_message_count) {
                        return std::numeric_limits<uint64_t>::max();
                    }
                    channel_message_count += count;
                }
                return std::max(statistics->messageCount, channel_message_count);
            }
            std::optional<std::pair<uint64_t, uint64_t>> time_range() const override {
                const std::optional<mcap::Statistics> &statistics = reader_.statistics();
                if (!statistics || statistics->messageCount == 0) {
                    return std::nullopt;
                }
                return std::pair{statistics->messageStartTime,
                                 statistics->messageEndTime};
            }

            std::optional<SerializedMessage> next() override {
                if (!iterator_ || *iterator_ == view_->end()) {
                    if (!last_problem_.empty()) {
                        throw std::runtime_error("failed while reading MCAP messages: " +
                                                 last_problem_);
                    }
                    return std::nullopt;
                }
                const mcap::MessageView &view = **iterator_;
                SerializedMessage result{
                        .topic_name = view.channel->topic,
                        .receive_timestamp = view.message.logTime,
                        .send_timestamp = view.message.publishTime,
                        .sequence = view.message.sequence,
                        .data = copy_bytes(view.message.data, view.message.dataSize)};
                ++(*iterator_);
                return result;
            }

            std::optional<SerializedMessage>
            first(const std::string &topic) override {
                mcap::McapReader reader;
                const mcap::Status open_status = reader.open(path_);
                if (!open_status.ok()) {
                    throw std::runtime_error(
                            "failed to reopen MCAP rosbag: " + open_status.message);
                }
                std::string problem;
                const mcap::Status summary_status = reader.readSummary(
                        mcap::ReadSummaryMethod::AllowFallbackScan,
                        [&problem](const mcap::Status &status) {
                            problem = status.message;
                        });
                if (!summary_status.ok()) {
                    throw std::runtime_error(
                            "failed to read MCAP summary: " +
                            (problem.empty() ? summary_status.message : problem));
                }
                problem.clear();
                mcap::ReadMessageOptions options;
                options.topicFilter = [&topic](std::string_view candidate) {
                    return candidate == topic;
                };
                options.readOrder = mcap::ReadMessageOptions::ReadOrder::LogTimeOrder;
                mcap::LinearMessageView view = reader.readMessages(
                        [&problem](const mcap::Status &status) {
                            problem = status.message;
                        },
                        options);
                const auto iterator = view.begin();
                if (iterator == view.end()) {
                    if (!problem.empty()) {
                        throw std::runtime_error(
                                "failed while reading first MCAP message: " + problem);
                    }
                    return std::nullopt;
                }
                const mcap::MessageView &message = *iterator;
                return SerializedMessage{
                        .topic_name = message.channel->topic,
                        .receive_timestamp = message.message.logTime,
                        .send_timestamp = message.message.publishTime,
                        .sequence = message.message.sequence,
                        .data = copy_bytes(message.message.data,
                                           message.message.dataSize)};
            }

            void seek(uint64_t timestamp) override { reset(timestamp); }

        private:
            void reset(uint64_t timestamp) {
                iterator_.reset();
                view_.reset();
                last_problem_.clear();
                mcap::ReadMessageOptions options;
                options.startTime = timestamp;
                // File order is the order exposed by rosbag2's SequentialReader. It
                // also supports MCAP files whose writers omit message indexes.
                options.readOrder = mcap::ReadMessageOptions::ReadOrder::FileOrder;
                view_ = std::make_unique<mcap::LinearMessageView>(reader_.readMessages(
                        [this](const mcap::Status &status) {
                            last_problem_ = status.message;
                        },
                        options));
                iterator_ = std::make_unique<mcap::LinearMessageView::Iterator>(
                        view_->begin());
            }

            mcap::McapReader reader_;
            std::string path_;
            std::vector<TopicMetadata> topics_;
            std::unique_ptr<mcap::LinearMessageView> view_;
            std::unique_ptr<mcap::LinearMessageView::Iterator> iterator_;
            std::string last_problem_;
        };

        class Ros1Backend final : public Backend {
        public:
            explicit Ros1Backend(const std::string &path) : reader_(path) {
                for (const auto &[id, connection]: reader_.connections()) {
                    topics_.push_back({.id = id,
                                       .name = connection.topic,
                                       .type = connection.type,
                                       .serialization_format = "ros1",
                                       .offered_qos_profiles = "",
                                       .type_description_hash = "",
                                       .schema_encoding = "ros1msg",
                                       .schema_data = connection.msg_def,
                                       .md5sum = connection.md5sum});
                }
            }

            BagFormat format() const override { return BagFormat::Ros1Bag; }
            const std::vector<TopicMetadata> &topics() const override { return topics_; }
            uint64_t message_count() const override { return reader_.message_count(); }
            std::optional<std::pair<uint64_t, uint64_t>> time_range() const override {
                return reader_.time_range();
            }

            std::optional<SerializedMessage> next() override {
                std::optional<rosbag_io::rosbag::MessageInfo> message =
                        reader_.read_next_message();
                if (!message) {
                    return std::nullopt;
                }
                return serialized_message(std::move(*message));
            }

            std::optional<SerializedMessage>
            first(const std::string &topic) override {
                std::optional<rosbag_io::rosbag::MessageInfo> message =
                        reader_.read_first_message(topic);
                if (!message) {
                    return std::nullopt;
                }
                return serialized_message(std::move(*message));
            }

            void seek(uint64_t timestamp) override { reader_.seek(timestamp); }

        private:
            static SerializedMessage serialized_message(
                    rosbag_io::rosbag::MessageInfo message) {
                std::vector<std::byte> data(message.data.size());
                std::transform(message.data.begin(), message.data.end(), data.begin(),
                               [](uint8_t value) { return static_cast<std::byte>(value); });
                const uint64_t timestamp =
                        static_cast<uint64_t>(message.sec) * 1'000'000'000ULL +
                        message.nsec;
                return SerializedMessage{.topic_name = std::move(message.topic),
                                         .receive_timestamp = timestamp,
                                         .send_timestamp = timestamp,
                                         .data = std::move(data)};
            }

            rosbag_io::rosbag::BagReader reader_;
            std::vector<TopicMetadata> topics_;
        };

    }// namespace

    class Reader::Impl {
    public:
        explicit Impl(const std::string &path) {
            switch (detect_format(path)) {
                case BagFormat::Ros1Bag:
                    backend_ = std::make_unique<Ros1Backend>(path);
                    break;
                case BagFormat::Ros2Sqlite:
                    backend_ = std::make_unique<SqliteBackend>(path);
                    break;
                case BagFormat::Mcap:
                    backend_ = std::make_unique<McapBackend>(path);
                    break;
                case BagFormat::Auto:
                    throw std::logic_error("auto is not a concrete rosbag format");
            }
        }

        bool has_next() {
            if (exhausted_) {
                return false;
            }
            if (!buffered_) {
                buffered_ = backend_->next();
                if (!buffered_) {
                    exhausted_ = true;
                }
            }
            return buffered_.has_value();
        }

        SerializedMessage read_next() {
            if (!has_next()) {
                throw std::out_of_range("no more rosbag messages");
            }
            SerializedMessage result = std::move(*buffered_);
            buffered_.reset();
            return result;
        }

        std::optional<SerializedMessage> read_first(const std::string &topic) {
            return backend_->first(topic);
        }

        void seek(uint64_t timestamp) {
            buffered_.reset();
            backend_->seek(timestamp);
            exhausted_ = false;
        }

        std::unique_ptr<Backend> backend_;
        std::optional<SerializedMessage> buffered_;
        bool exhausted_ = false;
    };

    Reader::Reader(const std::string &path) : impl_(std::make_unique<Impl>(path)) {}
    Reader::~Reader() = default;
    Reader::Reader(Reader &&) noexcept = default;
    Reader &Reader::operator=(Reader &&) noexcept = default;
    BagFormat Reader::format() const { return impl_->backend_->format(); }
    const std::vector<TopicMetadata> &Reader::topics() const {
        return impl_->backend_->topics();
    }
    uint64_t Reader::message_count() const {
        return impl_->backend_->message_count();
    }
    std::optional<std::pair<uint64_t, uint64_t>> Reader::time_range() const {
        return impl_->backend_->time_range();
    }
    bool Reader::has_next() { return impl_->has_next(); }
    SerializedMessage Reader::read_next() { return impl_->read_next(); }
    std::optional<SerializedMessage> Reader::read_first(const std::string &topic) {
        return impl_->read_first(topic);
    }
    void Reader::seek(uint64_t timestamp) { impl_->seek(timestamp); }

    const char *format_name(BagFormat format) {
        switch (format) {
            case BagFormat::Auto:
                return "auto";
            case BagFormat::Ros1Bag:
                return "ROS1 bag";
            case BagFormat::Ros2Sqlite:
                return "ROS2 SQLite3";
            case BagFormat::Mcap:
                return "MCAP";
        }
        return "unknown";
    }

}// namespace rosbag_io
