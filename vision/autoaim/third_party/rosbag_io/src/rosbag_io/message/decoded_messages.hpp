/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace rosbag_io::message {

    struct Time {
        int32_t sec = 0;
        uint32_t nanosec = 0;

        [[nodiscard]] double seconds() const {
            return static_cast<double>(sec) + static_cast<double>(nanosec) * 1e-9;
        }
    };

    struct Header {
        Time stamp;
        std::string frame_id;
    };

    struct Vector3 {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };

    struct Quaternion {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double w = 1.0;
    };

    struct Point {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };

    struct Pose {
        Point position;
        Quaternion orientation;
    };

    struct PoseWithCovariance {
        Pose pose;
        std::array<double, 36> covariance{};
    };

    struct Twist {
        Vector3 linear;
        Vector3 angular;
    };

    struct TwistWithCovariance {
        Twist twist;
        std::array<double, 36> covariance{};
    };

    struct PointField {
        std::string name;
        uint32_t offset = 0;
        uint8_t datatype = 0;
        uint32_t count = 0;
    };

    struct PointCloud2 {
        Header header;
        uint32_t height = 0;
        uint32_t width = 0;
        std::vector<PointField> fields;
        bool is_bigendian = false;
        uint32_t point_step = 0;
        uint32_t row_step = 0;
        std::vector<uint8_t> data;
        bool is_dense = false;
    };

    struct Imu {
        Header header;
        Quaternion orientation;
        std::array<double, 9> orientation_covariance{};
        Vector3 angular_velocity;
        std::array<double, 9> angular_velocity_covariance{};
        Vector3 linear_acceleration;
        std::array<double, 9> linear_acceleration_covariance{};
    };

    struct Odometry {
        Header header;
        std::string child_frame_id;
        PoseWithCovariance pose;
        TwistWithCovariance twist;
    };

    struct CompressedImage {
        Header header;
        std::string format;
        std::vector<uint8_t> data;
    };

    struct Image {
        Header header;
        uint32_t height = 0;
        uint32_t width = 0;
        std::string encoding;
        bool is_bigendian = false;
        uint32_t step = 0;
        std::vector<uint8_t> data;
    };

    struct NavSatStatus {
        static constexpr int8_t STATUS_UNKNOWN = -2;
        static constexpr int8_t STATUS_NO_FIX = -1;
        static constexpr int8_t STATUS_FIX = 0;
        static constexpr int8_t STATUS_SBAS_FIX = 1;
        static constexpr int8_t STATUS_GBAS_FIX = 2;

        static constexpr uint16_t SERVICE_UNKNOWN = 0;
        static constexpr uint16_t SERVICE_GPS = 1;
        static constexpr uint16_t SERVICE_GLONASS = 2;
        static constexpr uint16_t SERVICE_COMPASS = 4;
        static constexpr uint16_t SERVICE_GALILEO = 8;

        int8_t status = STATUS_NO_FIX;
        uint16_t service = SERVICE_UNKNOWN;
    };

    struct NavSatFix {
        static constexpr uint8_t COVARIANCE_TYPE_UNKNOWN = 0;
        static constexpr uint8_t COVARIANCE_TYPE_APPROXIMATED = 1;
        static constexpr uint8_t COVARIANCE_TYPE_DIAGONAL_KNOWN = 2;
        static constexpr uint8_t COVARIANCE_TYPE_KNOWN = 3;

        Header header;
        NavSatStatus status;
        double latitude = 0.0;
        double longitude = 0.0;
        double altitude = 0.0;
        std::array<double, 9> position_covariance{};
        uint8_t position_covariance_type = COVARIANCE_TYPE_UNKNOWN;
    };

    struct GnssTime {
        uint32_t week = 0;
        double seconds_of_week = 0.0;
    };

    struct GnssObservation {
        GnssTime time;
        uint32_t satellite = 0;
        std::vector<double> frequencies_hz;
        std::vector<double> carrier_to_noise_db_hz;
        std::vector<uint8_t> lost_lock_indicators;
        std::vector<uint8_t> codes;
        std::vector<double> pseudoranges_m;
        std::vector<double> pseudorange_std_m;
        std::vector<double> carrier_phases_cycles;
        std::vector<double> carrier_phase_std_cycles;
        std::vector<double> doppler_hz;
        std::vector<double> doppler_std_hz;
        std::vector<uint8_t> tracking_status;
    };

    struct GnssObservations {
        std::vector<GnssObservation> observations;
    };

    struct GnssEphemeris {
        uint32_t satellite = 0;
        GnssTime transmission_time;
        GnssTime ephemeris_reference_time;
        GnssTime clock_reference_time;
        double ephemeris_reference_tow_s = 0.0;
        uint32_t week = 0;
        uint32_t issue_of_data_ephemeris = 0;
        uint32_t issue_of_data_clock = 0;
        uint32_t health = 0;
        uint32_t code = 0;
        double user_range_accuracy_m = 0.0;
        double semi_major_axis_m = 0.0;
        double eccentricity = 0.0;
        double inclination_rad = 0.0;
        double argument_of_perigee_rad = 0.0;
        double ascending_node_longitude_rad = 0.0;
        double mean_anomaly_rad = 0.0;
        double mean_motion_difference_rad_s = 0.0;
        double ascending_node_rate_rad_s = 0.0;
        double inclination_rate_rad_s = 0.0;
        double latitude_correction_cos_rad = 0.0;
        double latitude_correction_sin_rad = 0.0;
        double radius_correction_cos_m = 0.0;
        double radius_correction_sin_m = 0.0;
        double inclination_correction_cos_rad = 0.0;
        double inclination_correction_sin_rad = 0.0;
        double clock_bias_s = 0.0;
        double clock_drift_s_s = 0.0;
        double clock_drift_rate_s_s2 = 0.0;
        double group_delay_0_s = 0.0;
        double group_delay_1_s = 0.0;
        double semi_major_axis_rate_m_s = 0.0;
        double mean_motion_rate_rad_s2 = 0.0;
    };

    struct GnssGlonassEphemeris {
        uint32_t satellite = 0;
        GnssTime transmission_time;
        GnssTime ephemeris_reference_time;
        int32_t frequency_channel = 0;
        uint32_t issue_of_data = 0;
        uint32_t health = 0;
        uint32_t age_days = 0;
        double user_range_accuracy_m = 0.0;
        std::array<double, 3> position_m{};
        std::array<double, 3> velocity_m_s{};
        std::array<double, 3> acceleration_m_s2{};
        double clock_bias_s = 0.0;
        double relative_frequency_bias = 0.0;
        double inter_frequency_delay_s = 0.0;
    };

    struct GnssIonosphereParameters {
        Header header;
        std::vector<double> values;
    };

    struct GnssReceiverPvt {
        GnssTime time;
        uint8_t fix_type = 0;
        bool valid_fix = false;
        bool differential_solution = false;
        uint8_t carrier_solution = 0;
        uint8_t satellites_used = 0;
        double latitude_deg = 0.0;
        double longitude_deg = 0.0;
        double altitude_m = 0.0;
        double height_mean_sea_level_m = 0.0;
        double horizontal_accuracy_m = 0.0;
        double vertical_accuracy_m = 0.0;
        double position_dop = 0.0;
        std::array<double, 3> velocity_ned_m_s{};
        double velocity_accuracy_m_s = 0.0;
    };

    struct LivoxPoint {
        uint32_t offset_time = 0;
        float x = 0.0F;
        float y = 0.0F;
        float z = 0.0F;
        uint8_t reflectivity = 0;
        uint8_t tag = 0;
        uint8_t line = 0;
    };

    struct LivoxCustomMessage {
        Header header;
        uint64_t timebase = 0;
        uint32_t point_num = 0;
        uint8_t lidar_id = 0;
        std::array<uint8_t, 3> reserved{};
        std::vector<LivoxPoint> points;
    };

}// namespace rosbag_io::message
