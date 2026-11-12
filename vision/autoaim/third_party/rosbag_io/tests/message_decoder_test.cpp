/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#include "rosbag_io/message_decoder.hpp"
#include "rosbag_io/serialization/decoded_messages_serialization.hpp"
#include <cstring>
#include <gtest/gtest.h>

namespace rosbag_io {

    namespace {

        template<typename Message>
        std::vector<std::byte> cdr(const Message &message) {
            return rosbag_io::serialization::serialize_cdr(message);
        }

        class Ros1Bytes {
            std::vector<std::byte> data_;

        public:
            template<typename T>
            void primitive(const T &value) {
                const size_t offset = data_.size();
                data_.resize(offset + sizeof(T));
                std::memcpy(data_.data() + offset, &value, sizeof(T));
            }

            void string(const std::string &value) {
                primitive(static_cast<uint32_t>(value.size()));
                const size_t offset = data_.size();
                data_.resize(offset + value.size());
                std::memcpy(data_.data() + offset, value.data(), value.size());
            }

            void header(uint32_t sequence, uint32_t sec, uint32_t nanosec,
                        const std::string &frame_id) {
                primitive(sequence);
                primitive(sec);
                primitive(nanosec);
                string(frame_id);
            }

            void vector3(double x, double y, double z) {
                primitive(x);
                primitive(y);
                primitive(z);
            }

            void quaternion(double x, double y, double z, double w) {
                primitive(x);
                primitive(y);
                primitive(z);
                primitive(w);
            }

            void doubles(size_t count, double start) {
                for (size_t index = 0; index < count; ++index) {
                    primitive(start + static_cast<double>(index));
                }
            }

            void bytes(std::initializer_list<uint8_t> values) {
                primitive(static_cast<uint32_t>(values.size()));
                for (const uint8_t value: values) {
                    primitive(value);
                }
            }

            template<typename T>
            void values(std::initializer_list<T> values) {
                primitive(static_cast<uint32_t>(values.size()));
                for (const T value: values) {
                    primitive(value);
                }
            }

            void gnss_time(uint32_t week, double seconds_of_week) {
                primitive(week);
                primitive(seconds_of_week);
            }

            [[nodiscard]] const std::vector<std::byte> &data() const {
                return data_;
            }
        };

        TEST(MessageDecoder, DecodesCdrMessagesWithoutRosTypesupport) {
            message::PointCloud2 point_cloud;
            point_cloud.header.stamp = {.sec = 12, .nanosec = 345};
            point_cloud.header.frame_id = "lidar";
            point_cloud.height = 1;
            point_cloud.width = 2;
            point_cloud.fields = {{.name = "x", .offset = 0, .datatype = 7, .count = 1}};
            point_cloud.point_step = 4;
            point_cloud.row_step = 8;
            point_cloud.data = {1, 2, 3, 4, 5, 6, 7, 8};
            point_cloud.is_dense = true;
            const message::PointCloud2 decoded_point_cloud =
                    decode_point_cloud2(cdr(point_cloud), "cdr");
            EXPECT_EQ(decoded_point_cloud.header.frame_id, "lidar");
            EXPECT_EQ(decoded_point_cloud.fields.front().name, "x");
            EXPECT_EQ(decoded_point_cloud.data, point_cloud.data);

            message::Imu imu;
            imu.header.stamp = {.sec = 23, .nanosec = 456};
            imu.angular_velocity = {.x = 1.0, .y = 2.0, .z = 3.0};
            imu.linear_acceleration = {.x = 4.0, .y = 5.0, .z = 6.0};
            const message::Imu decoded_imu = decode_imu(cdr(imu), "cdr");
            EXPECT_DOUBLE_EQ(decoded_imu.angular_velocity.y, 2.0);
            EXPECT_DOUBLE_EQ(decoded_imu.linear_acceleration.z, 6.0);

            message::Odometry odometry;
            odometry.header.stamp = {.sec = 34, .nanosec = 567};
            odometry.pose.pose.position = {.x = 7.0, .y = 8.0, .z = 9.0};
            odometry.twist.twist.linear.x = 10.0;
            odometry.twist.twist.angular.z = 11.0;
            const message::Odometry decoded_odometry =
                    decode_odometry(cdr(odometry), "cdr");
            EXPECT_DOUBLE_EQ(decoded_odometry.pose.pose.position.y, 8.0);
            EXPECT_DOUBLE_EQ(decoded_odometry.twist.twist.angular.z, 11.0);

            message::CompressedImage image;
            image.header.stamp = {.sec = 45, .nanosec = 678};
            image.format = "jpeg";
            image.data = {9, 8, 7};
            const message::CompressedImage decoded_image =
                    decode_compressed_image(cdr(image), "cdr");
            EXPECT_EQ(decoded_image.format, "jpeg");
            EXPECT_EQ(decoded_image.data, image.data);

            message::Image raw_image;
            raw_image.header.stamp = {.sec = 46, .nanosec = 679};
            raw_image.height = 2;
            raw_image.width = 3;
            raw_image.encoding = "rgb8";
            raw_image.step = 9;
            raw_image.data = {1, 2, 3, 4, 5, 6, 7, 8, 9,
                              10, 11, 12, 13, 14, 15, 16, 17, 18};
            const message::Image decoded_raw_image =
                    decode_image(cdr(raw_image), "cdr");
            EXPECT_EQ(decoded_raw_image.height, 2U);
            EXPECT_EQ(decoded_raw_image.width, 3U);
            EXPECT_EQ(decoded_raw_image.encoding, "rgb8");
            EXPECT_EQ(decoded_raw_image.step, 9U);
            EXPECT_EQ(decoded_raw_image.data, raw_image.data);

            message::NavSatFix fix;
            fix.header.stamp = {.sec = 47, .nanosec = 680};
            fix.header.frame_id = "gps";
            fix.status.status = message::NavSatStatus::STATUS_FIX;
            fix.status.service = message::NavSatStatus::SERVICE_GPS |
                                 message::NavSatStatus::SERVICE_GALILEO;
            fix.latitude = 22.3193;
            fix.longitude = 114.1694;
            fix.altitude = 12.5;
            fix.position_covariance = {0.5, 1.5, 2.5, 3.5, 4.5,
                                       5.5, 6.5, 7.5, 8.5};
            fix.position_covariance_type =
                    message::NavSatFix::COVARIANCE_TYPE_KNOWN;
            const message::NavSatFix decoded_fix =
                    decode_nav_sat_fix(cdr(fix), "cdr");
            EXPECT_EQ(decoded_fix.header.frame_id, "gps");
            EXPECT_EQ(decoded_fix.status.status,
                      message::NavSatStatus::STATUS_FIX);
            EXPECT_EQ(decoded_fix.status.service, 9U);
            EXPECT_DOUBLE_EQ(decoded_fix.latitude, 22.3193);
            EXPECT_DOUBLE_EQ(decoded_fix.longitude, 114.1694);
            EXPECT_DOUBLE_EQ(decoded_fix.altitude, 12.5);
            EXPECT_DOUBLE_EQ(decoded_fix.position_covariance.back(), 8.5);
            EXPECT_EQ(decoded_fix.position_covariance_type,
                      message::NavSatFix::COVARIANCE_TYPE_KNOWN);

            message::LivoxCustomMessage livox;
            livox.header.stamp = {.sec = 56, .nanosec = 789};
            livox.timebase = 123456789;
            livox.point_num = 1;
            livox.lidar_id = 2;
            livox.points = {{.offset_time = 42,
                             .x = 1.25F,
                             .y = 2.5F,
                             .z = 3.75F,
                             .reflectivity = 4,
                             .tag = 5,
                             .line = 6}};
            const message::LivoxCustomMessage decoded_livox =
                    decode_livox_custom_message(cdr(livox), "cdr");
            EXPECT_EQ(decoded_livox.timebase, livox.timebase);
            ASSERT_EQ(decoded_livox.points.size(), 1U);
            EXPECT_FLOAT_EQ(decoded_livox.points.front().z, 3.75F);
            EXPECT_EQ(decoded_livox.points.front().tag, 5);
        }

        TEST(MessageDecoder, DecodesRos1MessagesWithoutRosRuntime) {
            Ros1Bytes imu;
            imu.header(99, 12, 345, "imu");
            imu.quaternion(0.0, 0.0, 0.0, 1.0);
            imu.doubles(9, 1.0);
            imu.vector3(10.0, 11.0, 12.0);
            imu.doubles(9, 20.0);
            imu.vector3(30.0, 31.0, 32.0);
            imu.doubles(9, 40.0);
            const message::Imu decoded_imu = decode_imu(imu.data(), "ros1");
            EXPECT_EQ(decoded_imu.header.frame_id, "imu");
            EXPECT_DOUBLE_EQ(decoded_imu.angular_velocity.z, 12.0);
            EXPECT_DOUBLE_EQ(decoded_imu.linear_acceleration.x, 30.0);

            Ros1Bytes point_cloud;
            point_cloud.header(1, 2, 3, "lidar");
            point_cloud.primitive(uint32_t{1});
            point_cloud.primitive(uint32_t{2});
            point_cloud.primitive(uint32_t{1});
            point_cloud.string("x");
            point_cloud.primitive(uint32_t{0});
            point_cloud.primitive(uint8_t{7});
            point_cloud.primitive(uint32_t{1});
            point_cloud.primitive(uint8_t{0});
            point_cloud.primitive(uint32_t{4});
            point_cloud.primitive(uint32_t{8});
            point_cloud.bytes({1, 2, 3, 4, 5, 6, 7, 8});
            point_cloud.primitive(uint8_t{1});
            const message::PointCloud2 decoded_point_cloud =
                    decode_point_cloud2(point_cloud.data(), "ros1");
            EXPECT_EQ(decoded_point_cloud.width, 2U);
            EXPECT_EQ(decoded_point_cloud.fields.front().datatype, 7);
            EXPECT_EQ(decoded_point_cloud.data.size(), 8U);

            Ros1Bytes odometry;
            odometry.header(1, 2, 3, "odom");
            odometry.string("base");
            odometry.vector3(1.0, 2.0, 3.0);
            odometry.quaternion(0.0, 0.0, 0.0, 1.0);
            odometry.doubles(36, 0.0);
            odometry.vector3(4.0, 5.0, 6.0);
            odometry.vector3(7.0, 8.0, 9.0);
            odometry.doubles(36, 100.0);
            const message::Odometry decoded_odometry =
                    decode_odometry(odometry.data(), "ros1");
            EXPECT_DOUBLE_EQ(decoded_odometry.pose.pose.position.z, 3.0);
            EXPECT_DOUBLE_EQ(decoded_odometry.twist.twist.linear.x, 4.0);

            Ros1Bytes image;
            image.header(1, 2, 3, "camera");
            image.string("jpeg");
            image.bytes({3, 2, 1});
            const message::CompressedImage decoded_image =
                    decode_compressed_image(image.data(), "ros1");
            EXPECT_EQ(decoded_image.format, "jpeg");
            EXPECT_EQ(decoded_image.data, (std::vector<uint8_t>{3, 2, 1}));

            Ros1Bytes raw_image;
            raw_image.header(1, 2, 3, "camera");
            raw_image.primitive(uint32_t{2});
            raw_image.primitive(uint32_t{3});
            raw_image.string("mono8");
            raw_image.primitive(uint8_t{0});
            raw_image.primitive(uint32_t{4});
            raw_image.bytes({1, 2, 3, 0, 4, 5, 6, 0});
            const message::Image decoded_raw_image =
                    decode_image(raw_image.data(), "ros1");
            EXPECT_EQ(decoded_raw_image.height, 2U);
            EXPECT_EQ(decoded_raw_image.width, 3U);
            EXPECT_EQ(decoded_raw_image.encoding, "mono8");
            EXPECT_EQ(decoded_raw_image.step, 4U);
            EXPECT_EQ(decoded_raw_image.data,
                      (std::vector<uint8_t>{1, 2, 3, 0, 4, 5, 6, 0}));

            Ros1Bytes fix;
            fix.header(1, 47, 680, "gps");
            fix.primitive(int8_t{0});
            fix.primitive(uint16_t{9});
            fix.primitive(22.3193);
            fix.primitive(114.1694);
            fix.primitive(12.5);
            fix.doubles(9, 0.5);
            fix.primitive(uint8_t{3});
            const message::NavSatFix decoded_fix =
                    decode_nav_sat_fix(fix.data(), "ros1");
            EXPECT_EQ(decoded_fix.header.frame_id, "gps");
            EXPECT_EQ(decoded_fix.status.status, 0);
            EXPECT_EQ(decoded_fix.status.service, 9U);
            EXPECT_DOUBLE_EQ(decoded_fix.latitude, 22.3193);
            EXPECT_DOUBLE_EQ(decoded_fix.longitude, 114.1694);
            EXPECT_DOUBLE_EQ(decoded_fix.altitude, 12.5);
            EXPECT_DOUBLE_EQ(decoded_fix.position_covariance.back(), 8.5);
            EXPECT_EQ(decoded_fix.position_covariance_type, 3U);

            Ros1Bytes livox;
            livox.header(1, 2, 3, "livox");
            livox.primitive(uint64_t{123456});
            livox.primitive(uint32_t{1});
            livox.primitive(uint8_t{2});
            livox.primitive(uint8_t{0});
            livox.primitive(uint8_t{0});
            livox.primitive(uint8_t{0});
            livox.primitive(uint32_t{1});
            livox.primitive(uint32_t{42});
            livox.primitive(1.25F);
            livox.primitive(2.5F);
            livox.primitive(3.75F);
            livox.primitive(uint8_t{4});
            livox.primitive(uint8_t{5});
            livox.primitive(uint8_t{6});
            const message::LivoxCustomMessage decoded_livox =
                    decode_livox_custom_message(livox.data(), "ros1");
            EXPECT_EQ(decoded_livox.timebase, 123456U);
            ASSERT_EQ(decoded_livox.points.size(), 1U);
            EXPECT_EQ(decoded_livox.points.front().offset_time, 42U);
        }

        TEST(MessageDecoder, PropagatesInvalidPayloadAndEncodingErrors) {
            const std::vector<std::byte> invalid = {std::byte{0}};
            EXPECT_THROW(decode_imu(invalid, "cdr"), std::runtime_error);
            EXPECT_THROW(decode_imu(invalid, "ros1"), std::runtime_error);
            EXPECT_THROW(decode_imu(invalid, "unknown"), std::invalid_argument);
            EXPECT_THROW(decode_nav_sat_fix(invalid, "cdr"), std::runtime_error);
            EXPECT_THROW(decode_nav_sat_fix(invalid, "ros1"), std::runtime_error);
            EXPECT_THROW(decode_nav_sat_fix(invalid, "unknown"),
                         std::invalid_argument);
        }

        TEST(MessageDecoder, DecodesRos1GnssCommMessagesIntoTypedData) {
            Ros1Bytes observations;
            observations.primitive(uint32_t{1});
            observations.gnss_time(2200, 123.5);
            observations.primitive(uint32_t{7});
            observations.values<double>({1575.42e6, 1227.60e6});
            observations.values<double>({45.0, 40.0});
            observations.values<uint8_t>({0, 1});
            observations.values<uint8_t>({1, 2});
            observations.values<double>({20'000'001.0, 20'000'002.0});
            observations.values<double>({0.5, 0.6});
            observations.values<double>({100.0, 101.0});
            observations.values<double>({0.01, 0.02});
            observations.values<double>({-1000.0, -1001.0});
            observations.values<double>({0.1, 0.2});
            observations.values<uint8_t>({3, 7});
            const auto decoded_observations =
                    decode_gnss_observations(observations.data(), "ros1");
            ASSERT_EQ(decoded_observations.observations.size(), 1U);
            EXPECT_EQ(decoded_observations.observations.front().satellite, 7U);
            EXPECT_DOUBLE_EQ(
                    decoded_observations.observations.front().pseudoranges_m.back(),
                    20'000'002.0);

            Ros1Bytes ephemeris;
            ephemeris.primitive(uint32_t{8});
            ephemeris.gnss_time(2200, 1.0);
            ephemeris.gnss_time(2200, 2.0);
            ephemeris.gnss_time(2200, 3.0);
            ephemeris.primitive(4.0);
            for (uint32_t value = 5; value < 10; ++value)
                ephemeris.primitive(value);
            ephemeris.doubles(23, 10.0);
            const auto decoded_ephemeris =
                    decode_gnss_ephemeris(ephemeris.data(), "ros1");
            EXPECT_EQ(decoded_ephemeris.satellite, 8U);
            EXPECT_DOUBLE_EQ(decoded_ephemeris.semi_major_axis_m, 11.0);
            EXPECT_DOUBLE_EQ(decoded_ephemeris.mean_motion_rate_rad_s2, 32.0);

            Ros1Bytes glonass;
            glonass.primitive(uint32_t{9});
            glonass.gnss_time(2200, 5.0);
            glonass.gnss_time(2200, 6.0);
            glonass.primitive(int32_t{-7});
            glonass.primitive(uint32_t{10});
            glonass.primitive(uint32_t{11});
            glonass.primitive(uint32_t{12});
            glonass.doubles(13, 20.0);
            const auto decoded_glonass =
                    decode_gnss_glonass_ephemeris(glonass.data(), "ros1");
            EXPECT_EQ(decoded_glonass.frequency_channel, -7);
            EXPECT_DOUBLE_EQ(decoded_glonass.position_m[0], 21.0);
            EXPECT_DOUBLE_EQ(decoded_glonass.inter_frequency_delay_s, 32.0);

            Ros1Bytes ionosphere;
            ionosphere.header(1, 100, 200, "gnss");
            ionosphere.values<double>({1.0, 2.0, 3.0});
            const auto decoded_ionosphere = decode_gnss_ionosphere_parameters(
                    ionosphere.data(), "ros1");
            EXPECT_EQ(decoded_ionosphere.header.frame_id, "gnss");
            EXPECT_EQ(decoded_ionosphere.values.size(), 3U);

            Ros1Bytes pvt;
            pvt.gnss_time(2200, 7.0);
            pvt.primitive(uint8_t{3});
            pvt.primitive(uint8_t{1});
            pvt.primitive(uint8_t{0});
            pvt.primitive(uint8_t{2});
            pvt.primitive(uint8_t{15});
            pvt.doubles(11, 30.0);
            const auto decoded_pvt = decode_gnss_receiver_pvt(pvt.data(), "ros1");
            EXPECT_TRUE(decoded_pvt.valid_fix);
            EXPECT_EQ(decoded_pvt.satellites_used, 15U);
            EXPECT_DOUBLE_EQ(decoded_pvt.latitude_deg, 30.0);
            EXPECT_DOUBLE_EQ(decoded_pvt.velocity_accuracy_m_s, 40.0);

            EXPECT_THROW(decode_gnss_observations(observations.data(), "cdr"),
                         std::invalid_argument);
        }

    }// namespace

}// namespace rosbag_io
