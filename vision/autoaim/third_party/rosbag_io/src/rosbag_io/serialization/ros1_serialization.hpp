/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/serialization/common_macro.hpp"
#include <array>
#include <cstdint>
#include <cstring>
#include <string>
#include <type_traits>
#include <vector>

namespace rosbag_io::ros {

    // Output stream for serialization
    class OStream {
    public:
        OStream(uint8_t *data, uint32_t size)
            : data_(data), size_(size), offset_(0) {}

        void advance(uint32_t len) {
            offset_ += len;
        }

        [[nodiscard]] const uint8_t *getData() const {
            return data_;
        }

        [[nodiscard]] uint32_t getLength() const {
            return size_;
        }

        [[nodiscard]] uint32_t getSize() const {
            return offset_;
        }

        uint8_t *data_;
        uint32_t size_;
        uint32_t offset_;
    };

    // Input stream for deserialization
    class IStream {
    public:
        IStream(const uint8_t *data, uint32_t size)
            : data_(data), size_(size), offset_(0) {}

        void advance(uint32_t len) {
            offset_ += len;
        }

        [[nodiscard]] const uint8_t *getData() const {
            return data_;
        }

        [[nodiscard]] uint32_t getLength() const {
            return size_;
        }

        [[nodiscard]] uint32_t getRemaining() const {
            return size_ - offset_;
        }

        const uint8_t *data_;
        uint32_t size_;
        uint32_t offset_;
    };

    // Type trait to check if type is OStream or IStream
    template<typename T>
    struct is_stream : std::false_type {};
    template<>
    struct is_stream<OStream> : std::true_type {};
    template<>
    struct is_stream<IStream> : std::true_type {};

    // Primitive type serializers - ROS convention: (stream, value)
    inline void serialize(OStream &stream, uint8_t v) {
        *(reinterpret_cast<uint8_t *>(stream.data_ + stream.offset_)) = v;
        stream.advance(1);
    }

    inline void deserialize(IStream &stream, uint8_t &v) {
        v = *(reinterpret_cast<const uint8_t *>(stream.data_ + stream.offset_));
        stream.advance(1);
    }

    inline void serialize(OStream &stream, int8_t v) {
        *(reinterpret_cast<int8_t *>(stream.data_ + stream.offset_)) = v;
        stream.advance(1);
    }

    inline void deserialize(IStream &stream, int8_t &v) {
        v = *(reinterpret_cast<const int8_t *>(stream.data_ + stream.offset_));
        stream.advance(1);
    }

    inline void serialize(OStream &stream, uint16_t v) {
        uint16_t *ptr = reinterpret_cast<uint16_t *>(stream.data_ + stream.offset_);
        *ptr = v;
        stream.advance(2);
    }

    inline void deserialize(IStream &stream, uint16_t &v) {
        v = *(reinterpret_cast<const uint16_t *>(stream.data_ + stream.offset_));
        stream.advance(2);
    }

    inline void serialize(OStream &stream, int16_t v) {
        int16_t *ptr = reinterpret_cast<int16_t *>(stream.data_ + stream.offset_);
        *ptr = v;
        stream.advance(2);
    }

    inline void deserialize(IStream &stream, int16_t &v) {
        v = *(reinterpret_cast<const int16_t *>(stream.data_ + stream.offset_));
        stream.advance(2);
    }

    inline void serialize(OStream &stream, uint32_t v) {
        uint32_t *ptr = reinterpret_cast<uint32_t *>(stream.data_ + stream.offset_);
        *ptr = v;
        stream.advance(4);
    }

    inline void deserialize(IStream &stream, uint32_t &v) {
        v = *(reinterpret_cast<const uint32_t *>(stream.data_ + stream.offset_));
        stream.advance(4);
    }

    inline void serialize(OStream &stream, int32_t v) {
        int32_t *ptr = reinterpret_cast<int32_t *>(stream.data_ + stream.offset_);
        *ptr = v;
        stream.advance(4);
    }

    inline void deserialize(IStream &stream, int32_t &v) {
        v = *(reinterpret_cast<const int32_t *>(stream.data_ + stream.offset_));
        stream.advance(4);
    }

    inline void serialize(OStream &stream, uint64_t v) {
        uint64_t *ptr = reinterpret_cast<uint64_t *>(stream.data_ + stream.offset_);
        *ptr = v;
        stream.advance(8);
    }

    inline void deserialize(IStream &stream, uint64_t &v) {
        v = *(reinterpret_cast<const uint64_t *>(stream.data_ + stream.offset_));
        stream.advance(8);
    }

    inline void serialize(OStream &stream, int64_t v) {
        int64_t *ptr = reinterpret_cast<int64_t *>(stream.data_ + stream.offset_);
        *ptr = v;
        stream.advance(8);
    }

    inline void deserialize(IStream &stream, int64_t &v) {
        v = *(reinterpret_cast<const int64_t *>(stream.data_ + stream.offset_));
        stream.advance(8);
    }

    inline void serialize(OStream &stream, float v) {
        float *ptr = reinterpret_cast<float *>(stream.data_ + stream.offset_);
        *ptr = v;
        stream.advance(4);
    }

    inline void deserialize(IStream &stream, float &v) {
        v = *(reinterpret_cast<const float *>(stream.data_ + stream.offset_));
        stream.advance(4);
    }

    inline void serialize(OStream &stream, double v) {
        double *ptr = reinterpret_cast<double *>(stream.data_ + stream.offset_);
        *ptr = v;
        stream.advance(8);
    }

    inline void deserialize(IStream &stream, double &v) {
        v = *(reinterpret_cast<const double *>(stream.data_ + stream.offset_));
        stream.advance(8);
    }

    inline void serialize(OStream &stream, bool v) {
        uint8_t b = v ? 1 : 0;
        serialize(stream, b);
    }

    inline void deserialize(IStream &stream, bool &v) {
        uint8_t b;
        deserialize(stream, b);
        v = (b != 0);
    }

    // String serialization
    inline void serialize(OStream &stream, const std::string &str) {
        uint32_t len = static_cast<uint32_t>(str.size());
        serialize(stream, len);
        if (len > 0) {
            std::memcpy(stream.data_ + stream.offset_, str.data(), len);
            stream.advance(len);
        }
    }

    inline void deserialize(IStream &stream, std::string &str) {
        uint32_t len;
        deserialize(stream, len);
        str.resize(len);
        if (len > 0) {
            std::memcpy(&str[0], stream.data_ + stream.offset_, len);
            stream.advance(len);
        }
    }

    // Vector serialization
    template<typename T>
    inline void serialize(OStream &stream, const std::vector<T> &v) {
        uint32_t len = static_cast<uint32_t>(v.size());
        serialize(stream, len);
        for (uint32_t i = 0; i < len; ++i) {
            serialize(stream, v[i]);
        }
    }

    template<typename T>
    inline void deserialize(IStream &stream, std::vector<T> &v) {
        uint32_t len;
        deserialize(stream, len);
        v.resize(len);
        for (uint32_t i = 0; i < len; ++i) {
            deserialize(stream, v[i]);
        }
    }

    // Array serialization
    template<typename T, size_t N>
    inline void serialize(OStream &stream, const std::array<T, N> &arr) {
        for (size_t i = 0; i < N; ++i) {
            serialize(stream, arr[i]);
        }
    }

    template<typename T, size_t N>
    inline void deserialize(IStream &stream, std::array<T, N> &arr) {
        for (size_t i = 0; i < N; ++i) {
            deserialize(stream, arr[i]);
        }
    }

    // Length calculation for primitive types
    inline uint32_t serializationLength(uint8_t) { return 1; }
    inline uint32_t serializationLength(int8_t) { return 1; }
    inline uint32_t serializationLength(uint16_t) { return 2; }
    inline uint32_t serializationLength(int16_t) { return 2; }
    inline uint32_t serializationLength(uint32_t) { return 4; }
    inline uint32_t serializationLength(int32_t) { return 4; }
    inline uint32_t serializationLength(uint64_t) { return 8; }
    inline uint32_t serializationLength(int64_t) { return 8; }
    inline uint32_t serializationLength(float) { return 4; }
    inline uint32_t serializationLength(double) { return 8; }
    inline uint32_t serializationLength(bool) { return 1; }

    inline uint32_t serializationLength(const std::string &s) {
        return 4 + static_cast<uint32_t>(s.size());
    }

    // Default serializer template (to be specialized for custom types)
    namespace serialization {

        template<typename T>
        struct Serializer {
            template<typename Stream>
            static void write(Stream &stream, const T &t) {
                serialize(stream, t);
            }

            template<typename Stream>
            static void read(Stream &stream, T &t) {
                deserialize(stream, t);
            }

            static uint32_t serializedLength(const T &t) {
                return serializationLength(t);
            }
        };

    }// namespace serialization

    // Explicitly delete serialization for OStream/IStream to prevent infinite recursion
    uint32_t serializationLength(const OStream &) = delete;
    uint32_t serializationLength(const IStream &) = delete;

    // Generic serialize/deserialize that use Serializer template
    // Stream should be OStream or IStream, T is the type to serialize
    // Prevent serialization of stream types to avoid infinite recursion
    template<typename Stream, typename T>
    inline typename std::enable_if<!is_stream<T>::value>::type
    serialize(Stream &stream, const T &t) {
        serialization::Serializer<T>::write(stream, t);
    }

    template<typename Stream, typename T>
    inline void deserialize(Stream &stream, T &t) {
        serialization::Serializer<T>::read(stream, t);
    }

    // Generic serializationLength that uses Serializer template
    // MUST be defined before std::vector/array overloads
    template<typename T>
    inline uint32_t serializationLength(const T &t) {
        return serialization::Serializer<T>::serializedLength(t);
    }

    // Length calculation for std::vector - uses generic serializationLength above
    template<typename T>
    inline uint32_t serializationLength(const std::vector<T> &v) {
        uint32_t len = 4;
        for (const auto &item: v) {
            len += serializationLength(item);
        }
        return len;
    }

    // Length calculation for std::array - uses generic serializationLength above
    template<typename T, size_t N>
    inline uint32_t serializationLength(const std::array<T, N> &arr) {
        uint32_t len = 0;
        for (const auto &item: arr) {
            len += serializationLength(item);
        }
        return len;
    }

    // Helper functions for serialization namespace
    namespace serialization {
        // Helper function to serialize a type and return byte vector
        template<typename T>
        inline std::vector<uint8_t> serialize(const T &t) {
            uint32_t length = serializationLength(t);
            std::vector<uint8_t> buffer(length);
            OStream stream(buffer.data(), length);
            serialize(stream, t);
            return buffer;
        }

        // Helper function to deserialize from byte vector
        template<typename T>
        inline bool deserialize(const std::vector<uint8_t> &data, T &t) {
            if (data.empty()) {
                return false;
            }
            IStream stream(data.data(), static_cast<uint32_t>(data.size()));
            deserialize(stream, t);
            return true;
        }
    }// namespace serialization

}// namespace rosbag_io::ros

#define ROS_CODEC_SERIALIZE(v1) serialize(stream, t.v1);
#define ROS_CODEC_DESERIALIZE(v1) deserialize(stream, t.v1);
#define ROS_CODEC_SERIALIZED_LENGTH(v1) length += serializationLength(t.v1);

#define ROS_CODEC(CodecType, ...)                                     \
    namespace rosbag_io::ros::serialization {                         \
                                                                      \
        template<>                                                    \
        struct Serializer<CodecType> {                                \
            template<typename Stream>                                 \
            static void write(Stream &stream, const CodecType &t) {   \
                CODEC_PASTE(ROS_CODEC_SERIALIZE, __VA_ARGS__)         \
            }                                                         \
                                                                      \
            template<typename Stream>                                 \
            static void read(Stream &stream, CodecType &t) {          \
                CODEC_PASTE(ROS_CODEC_DESERIALIZE, __VA_ARGS__)       \
            }                                                         \
                                                                      \
            static uint32_t serializedLength(const CodecType &t) {    \
                uint32_t length = 0;                                  \
                CODEC_PASTE(ROS_CODEC_SERIALIZED_LENGTH, __VA_ARGS__) \
                return length;                                        \
            }                                                         \
        };                                                            \
                                                                      \
    }// namespace rosbag_io::ros::serialization
