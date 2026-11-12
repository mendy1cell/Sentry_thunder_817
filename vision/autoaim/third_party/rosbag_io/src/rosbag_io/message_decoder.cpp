/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/message_decoder.hpp"
#include "rosbag_io/serialization/decoded_messages_serialization.hpp"
#include <algorithm>
#include <bit>
#include <cstring>
#include <stdexcept>
#include <string_view>
#include <type_traits>

namespace rosbag_io {

    namespace {

        bool is_cdr(const std::string &format) {
            return format == "cdr" || format == "cdr2" ||
                   format == "ros2";
        }

        bool is_ros1(const std::string &format) {
            return format == "ros1" || format == "ros1msg";
        }

        template<typename Message>
        Message decode_cdr(const std::vector<std::byte> &data,
                           std::string_view type_name) {
            Message result;
            try {
                rosbag_io::serialization::deserialize_cdr_or_throw(
                        data.data(), data.size(), result);
            } catch (const std::exception &error) {
                throw std::runtime_error("failed to deserialize CDR " +
                                         std::string(type_name) + ": " +
                                         error.what());
            } catch (...) {
                throw std::runtime_error("failed to deserialize CDR " +
                                         std::string(type_name));
            }
            return result;
        }

        class Ros1Cursor {
            const std::byte *current_;
            const std::byte *end_;

        public:
            explicit Ros1Cursor(const std::vector<std::byte> &data)
                : current_(data.data()), end_(data.data() + data.size()) {}

            template<typename T>
            T primitive() {
                static_assert(std::is_arithmetic_v<T>);
                require(sizeof(T));
                T result;
                std::memcpy(&result, current_, sizeof(T));
                current_ += sizeof(T);
                if constexpr (std::endian::native == std::endian::big &&
                              sizeof(T) > 1) {
                    auto *bytes = reinterpret_cast<std::byte *>(&result);
                    std::reverse(bytes, bytes + sizeof(T));
                }
                return result;
            }

            std::string string() {
                const uint32_t size = primitive<uint32_t>();
                require(size);
                std::string result(reinterpret_cast<const char *>(current_), size);
                current_ += size;
                return result;
            }

            std::vector<uint8_t> bytes() {
                const uint32_t size = primitive<uint32_t>();
                require(size);
                std::vector<uint8_t> result(size);
                std::memcpy(result.data(), current_, size);
                current_ += size;
                return result;
            }

            template<typename T, typename DecodeElement>
            std::vector<T> vector(DecodeElement decode_element) {
                const uint32_t size = primitive<uint32_t>();
                if (size > remaining()) {
                    throw std::runtime_error("invalid ROS1 array length");
                }
                std::vector<T> result;
                result.reserve(size);
                for (uint32_t index = 0; index < size; ++index) {
                    result.push_back(decode_element(*this));
                }
                return result;
            }

            template<typename T>
            std::vector<T> primitive_vector() {
                const uint32_t size = primitive<uint32_t>();
                if (size > remaining() / sizeof(T)) {
                    throw std::runtime_error("invalid ROS1 primitive array length");
                }
                std::vector<T> result;
                result.reserve(size);
                for (uint32_t index = 0; index < size; ++index) {
                    result.push_back(primitive<T>());
                }
                return result;
            }

            [[nodiscard]] size_t remaining() const {
                return static_cast<size_t>(end_ - current_);
            }

            void finish(std::string_view type_name) const {
                if (current_ != end_) {
                    throw std::runtime_error("ROS1 " + std::string(type_name) +
                                             " has trailing bytes");
                }
            }

        private:
            void require(size_t size) const {
                if (size > static_cast<size_t>(end_ - current_)) {
                    throw std::runtime_error("truncated ROS1 message payload");
                }
            }
        };

        message::Time decode_time(Ros1Cursor &cursor) {
            return {.sec = static_cast<int32_t>(cursor.primitive<uint32_t>()),
                    .nanosec = cursor.primitive<uint32_t>()};
        }

        message::Header decode_header(Ros1Cursor &cursor) {
            static_cast<void>(cursor.primitive<uint32_t>());
            return {.stamp = decode_time(cursor), .frame_id = cursor.string()};
        }

        message::Vector3 decode_vector3(Ros1Cursor &cursor) {
            return {.x = cursor.primitive<double>(),
                    .y = cursor.primitive<double>(),
                    .z = cursor.primitive<double>()};
        }

        message::Quaternion decode_quaternion(Ros1Cursor &cursor) {
            return {.x = cursor.primitive<double>(),
                    .y = cursor.primitive<double>(),
                    .z = cursor.primitive<double>(),
                    .w = cursor.primitive<double>()};
        }

        template<size_t Size>
        std::array<double, Size> decode_double_array(Ros1Cursor &cursor) {
            std::array<double, Size> result{};
            for (double &value: result) {
                value = cursor.primitive<double>();
            }
            return result;
        }

        message::PointField decode_point_field(Ros1Cursor &cursor) {
            return {.name = cursor.string(),
                    .offset = cursor.primitive<uint32_t>(),
                    .datatype = cursor.primitive<uint8_t>(),
                    .count = cursor.primitive<uint32_t>()};
        }

        message::LivoxPoint decode_livox_point(Ros1Cursor &cursor) {
            return {.offset_time = cursor.primitive<uint32_t>(),
                    .x = cursor.primitive<float>(),
                    .y = cursor.primitive<float>(),
                    .z = cursor.primitive<float>(),
                    .reflectivity = cursor.primitive<uint8_t>(),
                    .tag = cursor.primitive<uint8_t>(),
                    .line = cursor.primitive<uint8_t>()};
        }

        message::GnssTime decode_gnss_time(Ros1Cursor &cursor) {
            return {.week = cursor.primitive<uint32_t>(),
                    .seconds_of_week = cursor.primitive<double>()};
        }

        message::GnssObservation decode_gnss_observation(Ros1Cursor &cursor) {
            message::GnssObservation result;
            result.time = decode_gnss_time(cursor);
            result.satellite = cursor.primitive<uint32_t>();
            result.frequencies_hz = cursor.primitive_vector<double>();
            result.carrier_to_noise_db_hz = cursor.primitive_vector<double>();
            result.lost_lock_indicators = cursor.primitive_vector<uint8_t>();
            result.codes = cursor.primitive_vector<uint8_t>();
            result.pseudoranges_m = cursor.primitive_vector<double>();
            result.pseudorange_std_m = cursor.primitive_vector<double>();
            result.carrier_phases_cycles = cursor.primitive_vector<double>();
            result.carrier_phase_std_cycles = cursor.primitive_vector<double>();
            result.doppler_hz = cursor.primitive_vector<double>();
            result.doppler_std_hz = cursor.primitive_vector<double>();
            result.tracking_status = cursor.primitive_vector<uint8_t>();
            return result;
        }

        message::GnssEphemeris decode_gnss_ephemeris_message(Ros1Cursor &cursor) {
            message::GnssEphemeris result;
            result.satellite = cursor.primitive<uint32_t>();
            result.transmission_time = decode_gnss_time(cursor);
            result.ephemeris_reference_time = decode_gnss_time(cursor);
            result.clock_reference_time = decode_gnss_time(cursor);
            result.ephemeris_reference_tow_s = cursor.primitive<double>();
            result.week = cursor.primitive<uint32_t>();
            result.issue_of_data_ephemeris = cursor.primitive<uint32_t>();
            result.issue_of_data_clock = cursor.primitive<uint32_t>();
            result.health = cursor.primitive<uint32_t>();
            result.code = cursor.primitive<uint32_t>();
            result.user_range_accuracy_m = cursor.primitive<double>();
            result.semi_major_axis_m = cursor.primitive<double>();
            result.eccentricity = cursor.primitive<double>();
            result.inclination_rad = cursor.primitive<double>();
            result.argument_of_perigee_rad = cursor.primitive<double>();
            result.ascending_node_longitude_rad = cursor.primitive<double>();
            result.mean_anomaly_rad = cursor.primitive<double>();
            result.mean_motion_difference_rad_s = cursor.primitive<double>();
            result.ascending_node_rate_rad_s = cursor.primitive<double>();
            result.inclination_rate_rad_s = cursor.primitive<double>();
            result.latitude_correction_cos_rad = cursor.primitive<double>();
            result.latitude_correction_sin_rad = cursor.primitive<double>();
            result.radius_correction_cos_m = cursor.primitive<double>();
            result.radius_correction_sin_m = cursor.primitive<double>();
            result.inclination_correction_cos_rad = cursor.primitive<double>();
            result.inclination_correction_sin_rad = cursor.primitive<double>();
            result.clock_bias_s = cursor.primitive<double>();
            result.clock_drift_s_s = cursor.primitive<double>();
            result.clock_drift_rate_s_s2 = cursor.primitive<double>();
            result.group_delay_0_s = cursor.primitive<double>();
            result.group_delay_1_s = cursor.primitive<double>();
            result.semi_major_axis_rate_m_s = cursor.primitive<double>();
            result.mean_motion_rate_rad_s2 = cursor.primitive<double>();
            return result;
        }

        message::GnssGlonassEphemeris decode_gnss_glonass_ephemeris_message(
                Ros1Cursor &cursor) {
            message::GnssGlonassEphemeris result;
            result.satellite = cursor.primitive<uint32_t>();
            result.transmission_time = decode_gnss_time(cursor);
            result.ephemeris_reference_time = decode_gnss_time(cursor);
            result.frequency_channel = cursor.primitive<int32_t>();
            result.issue_of_data = cursor.primitive<uint32_t>();
            result.health = cursor.primitive<uint32_t>();
            result.age_days = cursor.primitive<uint32_t>();
            result.user_range_accuracy_m = cursor.primitive<double>();
            for (double &component: result.position_m) component = cursor.primitive<double>();
            for (double &component: result.velocity_m_s) component = cursor.primitive<double>();
            for (double &component: result.acceleration_m_s2) component = cursor.primitive<double>();
            result.clock_bias_s = cursor.primitive<double>();
            result.relative_frequency_bias = cursor.primitive<double>();
            result.inter_frequency_delay_s = cursor.primitive<double>();
            return result;
        }

        message::GnssReceiverPvt decode_gnss_receiver_pvt_message(
                Ros1Cursor &cursor) {
            message::GnssReceiverPvt result;
            result.time = decode_gnss_time(cursor);
            result.fix_type = cursor.primitive<uint8_t>();
            result.valid_fix = cursor.primitive<uint8_t>() != 0;
            result.differential_solution = cursor.primitive<uint8_t>() != 0;
            result.carrier_solution = cursor.primitive<uint8_t>();
            result.satellites_used = cursor.primitive<uint8_t>();
            result.latitude_deg = cursor.primitive<double>();
            result.longitude_deg = cursor.primitive<double>();
            result.altitude_m = cursor.primitive<double>();
            result.height_mean_sea_level_m = cursor.primitive<double>();
            result.horizontal_accuracy_m = cursor.primitive<double>();
            result.vertical_accuracy_m = cursor.primitive<double>();
            result.position_dop = cursor.primitive<double>();
            for (double &component: result.velocity_ned_m_s) component = cursor.primitive<double>();
            result.velocity_accuracy_m_s = cursor.primitive<double>();
            return result;
        }

        template<typename Message, typename DecodeRos1>
        Message decode_ros1_only(const std::vector<std::byte> &data,
                                 const std::string &format,
                                 std::string_view type_name,
                                 DecodeRos1 decode_ros1) {
            if (!is_ros1(format)) {
                throw std::invalid_argument("unsupported serialization format '" +
                                            format + "' for " +
                                            std::string(type_name));
            }
            try {
                Ros1Cursor cursor(data);
                Message result = decode_ros1(cursor);
                cursor.finish(type_name);
                return result;
            } catch (const std::exception &error) {
                throw std::runtime_error("failed to deserialize ROS1 " +
                                         std::string(type_name) + ": " +
                                         error.what());
            }
        }

        template<typename Message, typename DecodeRos1>
        Message decode(const std::vector<std::byte> &data,
                       const std::string &format, std::string_view type_name,
                       DecodeRos1 decode_ros1) {
            if (is_cdr(format)) {
                return decode_cdr<Message>(data, type_name);
            }
            if (!is_ros1(format)) {
                throw std::invalid_argument("unsupported serialization format '" +
                                            format + "' for " +
                                            std::string(type_name));
            }
            try {
                Ros1Cursor cursor(data);
                Message result = decode_ros1(cursor);
                cursor.finish(type_name);
                return result;
            } catch (const std::exception &error) {
                throw std::runtime_error("failed to deserialize ROS1 " +
                                         std::string(type_name) + ": " +
                                         error.what());
            }
        }

    }// namespace

    message::PointCloud2 decode_point_cloud2(
            const std::vector<std::byte> &data,
            const std::string &serialization_format) {
        return decode<message::PointCloud2>(
                data, serialization_format, "sensor_msgs/PointCloud2",
                [](Ros1Cursor &cursor) {
                    message::PointCloud2 result;
                    result.header = decode_header(cursor);
                    result.height = cursor.primitive<uint32_t>();
                    result.width = cursor.primitive<uint32_t>();
                    result.fields = cursor.vector<message::PointField>(
                            decode_point_field);
                    result.is_bigendian = cursor.primitive<uint8_t>() != 0;
                    result.point_step = cursor.primitive<uint32_t>();
                    result.row_step = cursor.primitive<uint32_t>();
                    result.data = cursor.bytes();
                    result.is_dense = cursor.primitive<uint8_t>() != 0;
                    return result;
                });
    }

    message::Imu decode_imu(const std::vector<std::byte> &data,
                            const std::string &serialization_format) {
        return decode<message::Imu>(
                data, serialization_format, "sensor_msgs/Imu",
                [](Ros1Cursor &cursor) {
                    message::Imu result;
                    result.header = decode_header(cursor);
                    result.orientation = decode_quaternion(cursor);
                    result.orientation_covariance = decode_double_array<9>(cursor);
                    result.angular_velocity = decode_vector3(cursor);
                    result.angular_velocity_covariance =
                            decode_double_array<9>(cursor);
                    result.linear_acceleration = decode_vector3(cursor);
                    result.linear_acceleration_covariance =
                            decode_double_array<9>(cursor);
                    return result;
                });
    }

    message::Odometry decode_odometry(
            const std::vector<std::byte> &data,
            const std::string &serialization_format) {
        return decode<message::Odometry>(
                data, serialization_format, "nav_msgs/Odometry",
                [](Ros1Cursor &cursor) {
                    message::Odometry result;
                    result.header = decode_header(cursor);
                    result.child_frame_id = cursor.string();
                    result.pose.pose.position = {
                            .x = cursor.primitive<double>(),
                            .y = cursor.primitive<double>(),
                            .z = cursor.primitive<double>()};
                    result.pose.pose.orientation = decode_quaternion(cursor);
                    result.pose.covariance = decode_double_array<36>(cursor);
                    result.twist.twist.linear = decode_vector3(cursor);
                    result.twist.twist.angular = decode_vector3(cursor);
                    result.twist.covariance = decode_double_array<36>(cursor);
                    return result;
                });
    }

    message::CompressedImage decode_compressed_image(
            const std::vector<std::byte> &data,
            const std::string &serialization_format) {
        return decode<message::CompressedImage>(
                data, serialization_format, "sensor_msgs/CompressedImage",
                [](Ros1Cursor &cursor) {
                    return message::CompressedImage{
                            .header = decode_header(cursor),
                            .format = cursor.string(),
                            .data = cursor.bytes()};
                });
    }

    message::Image decode_image(
            const std::vector<std::byte> &data,
            const std::string &serialization_format) {
        return decode<message::Image>(
                data, serialization_format, "sensor_msgs/Image",
                [](Ros1Cursor &cursor) {
                    message::Image result;
                    result.header = decode_header(cursor);
                    result.height = cursor.primitive<uint32_t>();
                    result.width = cursor.primitive<uint32_t>();
                    result.encoding = cursor.string();
                    result.is_bigendian = cursor.primitive<uint8_t>() != 0;
                    result.step = cursor.primitive<uint32_t>();
                    result.data = cursor.bytes();
                    return result;
                });
    }

    message::NavSatFix decode_nav_sat_fix(
            const std::vector<std::byte> &data,
            const std::string &serialization_format) {
        return decode<message::NavSatFix>(
                data, serialization_format, "sensor_msgs/NavSatFix",
                [](Ros1Cursor &cursor) {
                    message::NavSatFix result;
                    result.header = decode_header(cursor);
                    result.status.status = cursor.primitive<int8_t>();
                    result.status.service = cursor.primitive<uint16_t>();
                    result.latitude = cursor.primitive<double>();
                    result.longitude = cursor.primitive<double>();
                    result.altitude = cursor.primitive<double>();
                    result.position_covariance = decode_double_array<9>(cursor);
                    result.position_covariance_type = cursor.primitive<uint8_t>();
                    return result;
                });
    }

    message::GnssObservations decode_gnss_observations(
            const std::vector<std::byte> &data,
            const std::string &serialization_format) {
        return decode_ros1_only<message::GnssObservations>(
                data, serialization_format, "gnss_comm/GnssMeasMsg",
                [](Ros1Cursor &cursor) {
                    return message::GnssObservations{
                            .observations = cursor.vector<message::GnssObservation>(
                                    decode_gnss_observation)};
                });
    }

    message::GnssEphemeris decode_gnss_ephemeris(
            const std::vector<std::byte> &data,
            const std::string &serialization_format) {
        return decode_ros1_only<message::GnssEphemeris>(
                data, serialization_format, "gnss_comm/GnssEphemMsg",
                decode_gnss_ephemeris_message);
    }

    message::GnssGlonassEphemeris decode_gnss_glonass_ephemeris(
            const std::vector<std::byte> &data,
            const std::string &serialization_format) {
        return decode_ros1_only<message::GnssGlonassEphemeris>(
                data, serialization_format, "gnss_comm/GnssGloEphemMsg",
                decode_gnss_glonass_ephemeris_message);
    }

    message::GnssIonosphereParameters decode_gnss_ionosphere_parameters(
            const std::vector<std::byte> &data,
            const std::string &serialization_format) {
        return decode_ros1_only<message::GnssIonosphereParameters>(
                data, serialization_format, "gnss_comm/StampedFloat64Array",
                [](Ros1Cursor &cursor) {
                    return message::GnssIonosphereParameters{
                            .header = decode_header(cursor),
                            .values = cursor.primitive_vector<double>()};
                });
    }

    message::GnssReceiverPvt decode_gnss_receiver_pvt(
            const std::vector<std::byte> &data,
            const std::string &serialization_format) {
        return decode_ros1_only<message::GnssReceiverPvt>(
                data, serialization_format, "gnss_comm/GnssPVTSolnMsg",
                decode_gnss_receiver_pvt_message);
    }

    message::LivoxCustomMessage decode_livox_custom_message(
            const std::vector<std::byte> &data,
            const std::string &serialization_format) {
        return decode<message::LivoxCustomMessage>(
                data, serialization_format, "livox_ros_driver/CustomMsg",
                [](Ros1Cursor &cursor) {
                    message::LivoxCustomMessage result;
                    result.header = decode_header(cursor);
                    result.timebase = cursor.primitive<uint64_t>();
                    result.point_num = cursor.primitive<uint32_t>();
                    result.lidar_id = cursor.primitive<uint8_t>();
                    for (uint8_t &value: result.reserved) {
                        value = cursor.primitive<uint8_t>();
                    }
                    result.points = cursor.vector<message::LivoxPoint>(
                            decode_livox_point);
                    return result;
                });
    }

}// namespace rosbag_io
