/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/serialization/common_macro.hpp"
#include <cstddef>
#include <cstdint>
#include <fastcdr/Cdr.h>
#include <fastcdr/CdrSizeCalculator.hpp>
#include <fastcdr/FastBuffer.h>

#define CDR_CODEC_CALCULATE_SERIALIZED_SIZE(v1) calculated_size += calculate_serialized_size(t.v1, current_alignment);
#define CDR_CODEC_SERIALIZE(v1) serialize(t.v1);
#define CDR_CODEC_SERIALIZE_ARRAY(v1) serialize(t[count].v1);
#define CDR_CODEC_DESERIALIZE(v1) deserialize(t.v1);
#define CDR_CODEC_DESERIALIZE_ARRAY(v1) deserialize(t[count].v1);

#define CDR_CODEC(CodecType, ...)                                                               \
    namespace eprosima::fastcdr {                                                               \
                                                                                                \
        template<>                                                                              \
        inline size_t CdrSizeCalculator::calculate_serialized_size(const CodecType &t,          \
                                                                   size_t &current_alignment) { \
            size_t calculated_size = 0;                                                         \
            CODEC_PASTE(CDR_CODEC_CALCULATE_SERIALIZED_SIZE, __VA_ARGS__)                       \
            return calculated_size;                                                             \
        }                                                                                       \
                                                                                                \
        template<>                                                                              \
        inline Cdr &Cdr::serialize(const CodecType &t) {                                        \
            CODEC_PASTE(CDR_CODEC_SERIALIZE, __VA_ARGS__)                                       \
            return *this;                                                                       \
        }                                                                                       \
                                                                                                \
        template<>                                                                              \
        inline Cdr &Cdr::serialize_array(const CodecType *t, size_t num_elements) {             \
            for (size_t count = 0; count < num_elements; ++count) {                             \
                CODEC_PASTE(CDR_CODEC_SERIALIZE_ARRAY, __VA_ARGS__)                             \
            }                                                                                   \
            return *this;                                                                       \
        }                                                                                       \
                                                                                                \
        template<>                                                                              \
        inline Cdr &Cdr::deserialize(CodecType &t) {                                            \
            CODEC_PASTE(CDR_CODEC_DESERIALIZE, __VA_ARGS__)                                     \
            return *this;                                                                       \
        }                                                                                       \
                                                                                                \
        template<>                                                                              \
        inline Cdr &Cdr::deserialize_array(CodecType *t, size_t num_elements) {                 \
            for (size_t count = 0; count < num_elements; ++count) {                             \
                CODEC_PASTE(CDR_CODEC_DESERIALIZE_ARRAY, __VA_ARGS__)                           \
            }                                                                                   \
            return *this;                                                                       \
        }                                                                                       \
                                                                                                \
    }// namespace eprosima::fastcdr

namespace rosbag_io::serialization {

    template<typename T>
    size_t calculate_cdr_serialized_size(const T &t) {
        size_t current_alignment = 0;
        eprosima::fastcdr::CdrSizeCalculator cdr_size_calculator(eprosima::fastcdr::CdrVersion::XCDRv1, eprosima::fastcdr::EncodingAlgorithmFlag::PLAIN_CDR);
        return cdr_size_calculator.calculate_serialized_size(t, current_alignment) + 4;
    }

    template<typename T>
    bool serialize_cdr(std::byte *const data, uint64_t dataSize, const T &t) {
        try {
            eprosima::fastcdr::FastBuffer buffer(reinterpret_cast<char *const>(data), static_cast<size_t>(dataSize));
            eprosima::fastcdr::Cdr cdr(buffer, eprosima::fastcdr::Cdr::DEFAULT_ENDIAN, eprosima::fastcdr::CdrVersion::XCDRv1);
            cdr.set_encoding_flag(eprosima::fastcdr::EncodingAlgorithmFlag::PLAIN_CDR);
            cdr.serialize_encapsulation();
            cdr.serialize(t);
            return true;
        } catch (...) {
            return false;
        }
    }

    template<typename T>
    std::vector<std::byte> serialize_cdr(const T &t) {
        std::vector<std::byte> result;
        result.resize(calculate_cdr_serialized_size(t));
        serialize_cdr(result.data(), result.size(), t);
        return result;
    }

    template<typename T>
    void deserialize_cdr_or_throw(const std::byte *data, uint64_t dataSize, T &t) {
        eprosima::fastcdr::FastBuffer buffer(
                const_cast<char *const>(reinterpret_cast<const char *>(data)),
                static_cast<size_t>(dataSize));
        eprosima::fastcdr::Cdr cdr(
                buffer, eprosima::fastcdr::Cdr::LITTLE_ENDIANNESS,
                eprosima::fastcdr::CdrVersion::XCDRv1);
        cdr.set_encoding_flag(eprosima::fastcdr::EncodingAlgorithmFlag::PLAIN_CDR);
        cdr.read_encapsulation();
        cdr.deserialize(t);
    }

    template<typename T>
    bool deserialize_cdr(const std::byte *data, uint64_t dataSize, T &t) {
        try {
            deserialize_cdr_or_throw(data, dataSize, t);
            return true;
        } catch (...) {
            return false;
        }
    }

}// namespace rosbag_io::serialization
