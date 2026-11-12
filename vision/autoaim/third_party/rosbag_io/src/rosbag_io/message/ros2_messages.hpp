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

namespace rosbag_io::builtin_interfaces {

    struct Time {
        int32_t sec;
        uint32_t nanosec;
    };

    struct Duration {
        int32_t sec;
        uint32_t nanosec;
    };

}// namespace rosbag_io::builtin_interfaces

namespace rosbag_io::unique_identifier_msgs {

    struct UUID {
        std::array<uint8_t, 16> uuid;
    };

}// namespace rosbag_io::unique_identifier_msgs

namespace rosbag_io::test_interface_files {

    struct BasicTypes {
        bool bool_value;
        uint8_t byte_value;
        char char_value;
        float float32_value;
        double float64_value;
        int8_t int8_value;
        uint8_t uint8_value;
        int16_t int16_value;
        uint16_t uint16_value;
        int32_t int32_value;
        uint32_t uint32_value;
        int64_t int64_value;
        uint64_t uint64_value;
    };

    struct Constants {
        static constexpr bool BOOL_CONST = true;
        static constexpr uint8_t BYTE_CONST = 50;
        static constexpr char CHAR_CONST = 100;
        static constexpr float FLOAT32_CONST = 1.125;
        static constexpr double FLOAT64_CONST = 1.125;
        static constexpr int8_t INT8_CONST = -50;
        static constexpr uint8_t UINT8_CONST = 200;
        static constexpr int16_t INT16_CONST = -1000;
        static constexpr uint16_t UINT16_CONST = 2000;
        static constexpr int32_t INT32_CONST = -30000;
        static constexpr uint32_t UINT32_CONST = 60000;
        static constexpr int64_t INT64_CONST = -40000000;
        static constexpr uint64_t UINT64_CONST = 50000000;

        uint8_t structure_needs_at_least_one_member;
    };

    struct Defaults {
        bool bool_value;
        uint8_t byte_value;
        char char_value;
        float float32_value;
        double float64_value;
        int8_t int8_value;
        uint8_t uint8_value;
        int16_t int16_value;
        uint16_t uint16_value;
        int32_t int32_value;
        uint32_t uint32_value;
        int64_t int64_value;
        uint64_t uint64_value;
    };

    struct BoundedSequences {
        std::vector<bool> bool_values;
        std::vector<uint8_t> byte_values;
        std::vector<char> char_values;
        std::vector<float> float32_values;
        std::vector<double> float64_values;
        std::vector<int8_t> int8_values;
        std::vector<uint8_t> uint8_values;
        std::vector<int16_t> int16_values;
        std::vector<uint16_t> uint16_values;
        std::vector<int32_t> int32_values;
        std::vector<uint32_t> uint32_values;
        std::vector<int64_t> int64_values;
        std::vector<uint64_t> uint64_values;
        std::vector<std::string> string_values;
        std::vector<BasicTypes> basic_types_values;
        std::vector<Constants> constants_values;
        std::vector<Defaults> defaults_values;
        std::vector<bool> bool_values_default;
        std::vector<uint8_t> byte_values_default;
        std::vector<char> char_values_default;
        std::vector<float> float32_values_default;
        std::vector<double> float64_values_default;
        std::vector<int8_t> int8_values_default;
        std::vector<uint8_t> uint8_values_default;
        std::vector<int16_t> int16_values_default;
        std::vector<uint16_t> uint16_values_default;
        std::vector<int32_t> int32_values_default;
        std::vector<uint32_t> uint32_values_default;
        std::vector<int64_t> int64_values_default;
        std::vector<uint64_t> uint64_values_default;
        std::vector<std::string> string_values_default;
        int32_t alignment_check;
    };

    struct Arrays {
        std::array<bool, 3> bool_values{};
        std::array<uint8_t, 3> byte_values{};
        std::array<char, 3> char_values{};
        std::array<float, 3> float32_values{};
        std::array<double, 3> float64_values{};
        std::array<int8_t, 3> int8_values{};
        std::array<uint8_t, 3> uint8_values{};
        std::array<int16_t, 3> int16_values{};
        std::array<uint16_t, 3> uint16_values{};
        std::array<int32_t, 3> int32_values{};
        std::array<uint32_t, 3> uint32_values{};
        std::array<int64_t, 3> int64_values{};
        std::array<uint64_t, 3> uint64_values{};
        std::array<std::string, 3> string_values{};
        std::array<BasicTypes, 3> basic_types_values{};
        std::array<Constants, 3> constants_values{};
        std::array<Defaults, 3> defaults_values{};
        std::array<bool, 3> bool_values_default{};
        std::array<uint8_t, 3> byte_values_default{};
        std::array<char, 3> char_values_default{};
        std::array<float, 3> float32_values_default{};
        std::array<double, 3> float64_values_default{};
        std::array<int8_t, 3> int8_values_default{};
        std::array<uint8_t, 3> uint8_values_default{};
        std::array<int16_t, 3> int16_values_default{};
        std::array<uint16_t, 3> uint16_values_default{};
        std::array<int32_t, 3> int32_values_default{};
        std::array<uint32_t, 3> uint32_values_default{};
        std::array<int64_t, 3> int64_values_default{};
        std::array<uint64_t, 3> uint64_values_default{};
        std::array<std::string, 3> string_values_default{};
        int32_t alignment_check{};
    };

    struct UnboundedSequences {
        std::vector<bool> bool_values;
        std::vector<uint8_t> byte_values;
        std::vector<char> char_values;
        std::vector<float> float32_values;
        std::vector<double> float64_values;
        std::vector<int8_t> int8_values;
        std::vector<uint8_t> uint8_values;
        std::vector<int16_t> int16_values;
        std::vector<uint16_t> uint16_values;
        std::vector<int32_t> int32_values;
        std::vector<uint32_t> uint32_values;
        std::vector<int64_t> int64_values;
        std::vector<uint64_t> uint64_values;
        std::vector<std::string> string_values;
        std::vector<BasicTypes> basic_types_values;
        std::vector<Constants> constants_values;
        std::vector<Defaults> defaults_values;
        std::vector<bool> bool_values_default;
        std::vector<uint8_t> byte_values_default;
        std::vector<char> char_values_default;
        std::vector<float> float32_values_default;
        std::vector<double> float64_values_default;
        std::vector<int8_t> int8_values_default;
        std::vector<uint8_t> uint8_values_default;
        std::vector<int16_t> int16_values_default;
        std::vector<uint16_t> uint16_values_default;
        std::vector<int32_t> int32_values_default;
        std::vector<uint32_t> uint32_values_default;
        std::vector<int64_t> int64_values_default;
        std::vector<uint64_t> uint64_values_default;
        std::vector<std::string> string_values_default;
        int32_t alignment_check;
    };

    struct MultiNested {
        std::array<Arrays, 3> array_of_arrays;
        std::array<BoundedSequences, 3> array_of_bounded_sequences;
        std::array<UnboundedSequences, 3> array_of_unbounded_sequences;
        std::vector<Arrays> bounded_sequence_of_arrays;
        std::vector<BoundedSequences> bounded_sequence_of_bounded_sequences;
        std::vector<UnboundedSequences> bounded_sequence_of_unbounded_sequences;
        std::vector<Arrays> unbounded_sequence_of_arrays;
        std::vector<BoundedSequences> unbounded_sequence_of_bounded_sequences;
        std::vector<UnboundedSequences> unbounded_sequence_of_unbounded_sequences;
    };

    struct Empty {
        uint8_t structure_needs_at_least_one_member;
    };

    struct Strings {
        static constexpr const char *STRING_CONST = "Hello world!";

        std::string string_value;
        std::string string_value_default1;
        std::string string_value_default2;
        std::string string_value_default3;
        std::string string_value_default4;
        std::string string_value_default5;
        std::string bounded_string_value;
        std::string bounded_string_value_default1;
        std::string bounded_string_value_default2;
        std::string bounded_string_value_default3;
        std::string bounded_string_value_default4;
        std::string bounded_string_value_default5;
    };

    struct Nested {
        BasicTypes basic_types_value;
    };

    struct BoundedPlainSequences {
        std::vector<bool> bool_values;
        std::vector<uint8_t> byte_values;
        std::vector<char> char_values;
        std::vector<float> float32_values;
        std::vector<double> float64_values;
        std::vector<int8_t> int8_values;
        std::vector<uint8_t> uint8_values;
        std::vector<int16_t> int16_values;
        std::vector<uint16_t> uint16_values;
        std::vector<int32_t> int32_values;
        std::vector<uint32_t> uint32_values;
        std::vector<int64_t> int64_values;
        std::vector<uint64_t> uint64_values;
        std::vector<BasicTypes> basic_types_values;
        std::vector<Constants> constants_values;
        std::vector<Defaults> defaults_values;
        std::vector<bool> bool_values_default;
        std::vector<uint8_t> byte_values_default;
        std::vector<char> char_values_default;
        std::vector<float> float32_values_default;
        std::vector<double> float64_values_default;
        std::vector<int8_t> int8_values_default;
        std::vector<uint8_t> uint8_values_default;
        std::vector<int16_t> int16_values_default;
        std::vector<uint16_t> uint16_values_default;
        std::vector<int32_t> int32_values_default;
        std::vector<uint32_t> uint32_values_default;
        std::vector<int64_t> int64_values_default;
        std::vector<uint64_t> uint64_values_default;
        int32_t alignment_check;
    };

    struct WStrings {
        std::wstring wstring_value;
        std::wstring wstring_value_default1;
        std::wstring wstring_value_default2;
        std::wstring wstring_value_default3;
        std::array<std::wstring, 3> array_of_wstrings;
        std::vector<std::wstring> bounded_sequence_of_wstrings;
        std::vector<std::wstring> unbounded_sequence_of_wstrings;
    };

}// namespace rosbag_io::test_interface_files

namespace rosbag_io::std_msgs {

    struct MultiArrayDimension {
        std::string label;
        uint32_t size;
        uint32_t stride;
    };

    struct MultiArrayLayout {
        std::vector<MultiArrayDimension> dim;
        uint32_t data_offset;
    };

    struct Int8MultiArray {
        MultiArrayLayout layout;
        std::vector<int8_t> data;
    };

    struct Byte {
        uint8_t data;
    };

    struct Int64MultiArray {
        MultiArrayLayout layout;
        std::vector<int64_t> data;
    };

    struct Empty {
        uint8_t structure_needs_at_least_one_member;
    };

    struct UInt8MultiArray {
        MultiArrayLayout layout;
        std::vector<uint8_t> data;
    };

    struct Float32MultiArray {
        MultiArrayLayout layout;
        std::vector<float> data;
    };

    struct Float32 {
        float data;
    };

    struct UInt32MultiArray {
        MultiArrayLayout layout;
        std::vector<uint32_t> data;
    };

    struct UInt16MultiArray {
        MultiArrayLayout layout;
        std::vector<uint16_t> data;
    };

    struct ByteMultiArray {
        MultiArrayLayout layout;
        std::vector<uint8_t> data;
    };

    struct Int8 {
        int8_t data;
    };

    struct Int16MultiArray {
        MultiArrayLayout layout;
        std::vector<int16_t> data;
    };

    struct UInt16 {
        uint16_t data;
    };

    struct Float64 {
        double data;
    };

    struct UInt64 {
        uint64_t data;
    };

    struct Float64MultiArray {
        MultiArrayLayout layout;
        std::vector<double> data;
    };

    struct Bool {
        bool data;
    };

    struct UInt32 {
        uint32_t data;
    };

    struct UInt8 {
        uint8_t data;
    };

    struct Int32MultiArray {
        MultiArrayLayout layout;
        std::vector<int32_t> data;
    };

    struct UInt64MultiArray {
        MultiArrayLayout layout;
        std::vector<uint64_t> data;
    };

    struct Char {
        char data;
    };

    struct Int64 {
        int64_t data;
    };

    struct Header {
        rosbag_io::builtin_interfaces::Time stamp;
        std::string frame_id;
    };

    struct String {
        std::string data;
    };

    struct Int16 {
        int16_t data;
    };

    struct ColorRGBA {
        float r;
        float g;
        float b;
        float a;
    };

    struct Int32 {
        int32_t data;
    };

}// namespace rosbag_io::std_msgs

namespace rosbag_io::action_msgs {

    struct GoalInfo {
        rosbag_io::unique_identifier_msgs::UUID goal_id;
        rosbag_io::builtin_interfaces::Time stamp;
    };

    struct GoalStatus {
        static constexpr int8_t STATUS_UNKNOWN = 0;
        static constexpr int8_t STATUS_ACCEPTED = 1;
        static constexpr int8_t STATUS_EXECUTING = 2;
        static constexpr int8_t STATUS_CANCELING = 3;
        static constexpr int8_t STATUS_SUCCEEDED = 4;
        static constexpr int8_t STATUS_CANCELED = 5;
        static constexpr int8_t STATUS_ABORTED = 6;

        GoalInfo goal_info;
        int8_t status;
    };

    struct GoalStatusArray {
        std::vector<GoalStatus> status_list;
    };

}// namespace rosbag_io::action_msgs

namespace rosbag_io::diagnostic_msgs {

    struct KeyValue {
        std::string key;
        std::string value;
    };

    struct DiagnosticStatus {
        static constexpr uint8_t OK = 0;
        static constexpr uint8_t WARN = 1;
        static constexpr uint8_t ERROR = 2;
        static constexpr uint8_t STALE = 3;

        uint8_t level;
        std::string name;
        std::string message;
        std::string hardware_id;
        std::vector<KeyValue> values;
    };

    struct DiagnosticArray {
        rosbag_io::std_msgs::Header header;
        std::vector<DiagnosticStatus> status;
    };

}// namespace rosbag_io::diagnostic_msgs

namespace rosbag_io::geometry_msgs {

    struct Quaternion {
        double x;
        double y;
        double z;
        double w;
    };

    struct Vector3 {
        double x;
        double y;
        double z;
    };

    struct Transform {
        Vector3 translation;
        Quaternion rotation;
    };

    struct Twist {
        Vector3 linear;
        Vector3 angular;
    };

    struct TwistStamped {
        rosbag_io::std_msgs::Header header;
        Twist twist;
    };

    struct Vector3Stamped {
        rosbag_io::std_msgs::Header header;
        Vector3 vector;
    };

    struct Accel {
        Vector3 linear;
        Vector3 angular;
    };

    struct AccelStamped {
        rosbag_io::std_msgs::Header header;
        Accel accel;
    };

    struct TransformStamped {
        rosbag_io::std_msgs::Header header;
        std::string child_frame_id;
        Transform transform;
    };

    struct Point32 {
        float x;
        float y;
        float z;
    };

    struct Polygon {
        std::vector<Point32> points;
    };

    struct PolygonInstance {
        rosbag_io::geometry_msgs::Polygon polygon;
        int64_t id;
    };

    struct PolygonInstanceStamped {
        rosbag_io::std_msgs::Header header;
        rosbag_io::geometry_msgs::PolygonInstance polygon;
    };

    struct Wrench {
        Vector3 force;
        Vector3 torque;
    };

    struct WrenchStamped {
        rosbag_io::std_msgs::Header header;
        Wrench wrench;
    };

    struct AccelWithCovariance {
        Accel accel;
        std::array<double, 36> covariance;
    };

    struct AccelWithCovarianceStamped {
        rosbag_io::std_msgs::Header header;
        AccelWithCovariance accel;
    };

    struct Point {
        double x;
        double y;
        double z;
    };

    struct Pose {
        Point position;
        Quaternion orientation;
    };

    struct PoseStamped {
        rosbag_io::std_msgs::Header header;
        Pose pose;
    };

    struct PointStamped {
        rosbag_io::std_msgs::Header header;
        Point point;
    };

    struct QuaternionStamped {
        rosbag_io::std_msgs::Header header;
        Quaternion quaternion;
    };

    struct PoseArray {
        rosbag_io::std_msgs::Header header;
        std::vector<Pose> poses;
    };

    struct TwistWithCovariance {
        Twist twist;
        std::array<double, 36> covariance;
    };

    struct TwistWithCovarianceStamped {
        rosbag_io::std_msgs::Header header;
        TwistWithCovariance twist;
    };

    struct Inertia {
        double m;
        rosbag_io::geometry_msgs::Vector3 com;
        double ixx;
        double ixy;
        double ixz;
        double iyy;
        double iyz;
        double izz;
    };

    struct InertiaStamped {
        rosbag_io::std_msgs::Header header;
        Inertia inertia;
    };

    struct VelocityStamped {
        rosbag_io::std_msgs::Header header;
        std::string body_frame_id;
        std::string reference_frame_id;
        Twist velocity;
    };

    struct PoseWithCovariance {
        Pose pose;
        std::array<double, 36> covariance;
    };

    struct PolygonStamped {
        rosbag_io::std_msgs::Header header;
        Polygon polygon;
    };

    struct PoseWithCovarianceStamped {
        rosbag_io::std_msgs::Header header;
        PoseWithCovariance pose;
    };

}// namespace rosbag_io::geometry_msgs

namespace rosbag_io::lifecycle_msgs {

    struct Transition {
        static constexpr uint8_t TRANSITION_CREATE = 0;
        static constexpr uint8_t TRANSITION_CONFIGURE = 1;
        static constexpr uint8_t TRANSITION_CLEANUP = 2;
        static constexpr uint8_t TRANSITION_ACTIVATE = 3;
        static constexpr uint8_t TRANSITION_DEACTIVATE = 4;
        static constexpr uint8_t TRANSITION_UNCONFIGURED_SHUTDOWN = 5;
        static constexpr uint8_t TRANSITION_INACTIVE_SHUTDOWN = 6;
        static constexpr uint8_t TRANSITION_ACTIVE_SHUTDOWN = 7;
        static constexpr uint8_t TRANSITION_DESTROY = 8;
        static constexpr uint8_t TRANSITION_ON_CONFIGURE_SUCCESS = 10;
        static constexpr uint8_t TRANSITION_ON_CONFIGURE_FAILURE = 11;
        static constexpr uint8_t TRANSITION_ON_CONFIGURE_ERROR = 12;
        static constexpr uint8_t TRANSITION_ON_CLEANUP_SUCCESS = 20;
        static constexpr uint8_t TRANSITION_ON_CLEANUP_FAILURE = 21;
        static constexpr uint8_t TRANSITION_ON_CLEANUP_ERROR = 22;
        static constexpr uint8_t TRANSITION_ON_ACTIVATE_SUCCESS = 30;
        static constexpr uint8_t TRANSITION_ON_ACTIVATE_FAILURE = 31;
        static constexpr uint8_t TRANSITION_ON_ACTIVATE_ERROR = 32;
        static constexpr uint8_t TRANSITION_ON_DEACTIVATE_SUCCESS = 40;
        static constexpr uint8_t TRANSITION_ON_DEACTIVATE_FAILURE = 41;
        static constexpr uint8_t TRANSITION_ON_DEACTIVATE_ERROR = 42;
        static constexpr uint8_t TRANSITION_ON_SHUTDOWN_SUCCESS = 50;
        static constexpr uint8_t TRANSITION_ON_SHUTDOWN_FAILURE = 51;
        static constexpr uint8_t TRANSITION_ON_SHUTDOWN_ERROR = 52;
        static constexpr uint8_t TRANSITION_ON_ERROR_SUCCESS = 60;
        static constexpr uint8_t TRANSITION_ON_ERROR_FAILURE = 61;
        static constexpr uint8_t TRANSITION_ON_ERROR_ERROR = 62;
        static constexpr uint8_t TRANSITION_CALLBACK_SUCCESS = 97;
        static constexpr uint8_t TRANSITION_CALLBACK_FAILURE = 98;
        static constexpr uint8_t TRANSITION_CALLBACK_ERROR = 99;

        uint8_t id;
        std::string label;
    };

    struct State {
        static constexpr uint8_t PRIMARY_STATE_UNKNOWN = 0;
        static constexpr uint8_t PRIMARY_STATE_UNCONFIGURED = 1;
        static constexpr uint8_t PRIMARY_STATE_INACTIVE = 2;
        static constexpr uint8_t PRIMARY_STATE_ACTIVE = 3;
        static constexpr uint8_t PRIMARY_STATE_FINALIZED = 4;
        static constexpr uint8_t TRANSITION_STATE_CONFIGURING = 10;
        static constexpr uint8_t TRANSITION_STATE_CLEANINGUP = 11;
        static constexpr uint8_t TRANSITION_STATE_SHUTTINGDOWN = 12;
        static constexpr uint8_t TRANSITION_STATE_ACTIVATING = 13;
        static constexpr uint8_t TRANSITION_STATE_DEACTIVATING = 14;
        static constexpr uint8_t TRANSITION_STATE_ERRORPROCESSING = 15;

        uint8_t id;
        std::string label;
    };

    struct TransitionEvent {
        rosbag_io::builtin_interfaces::Time stamp;
        Transition transition;
        State start_state;
        State goal_state;
    };

    struct TransitionDescription {
        Transition transition;
        State start_state;
        State goal_state;
    };

}// namespace rosbag_io::lifecycle_msgs

namespace rosbag_io::nav_msgs {

    struct TrajectoryPoint {
        rosbag_io::std_msgs::Header header;
        rosbag_io::geometry_msgs::Pose pose;
        rosbag_io::geometry_msgs::Twist velocity;
        rosbag_io::geometry_msgs::Accel acceleration;
        rosbag_io::geometry_msgs::Wrench effort;
    };

    struct Trajectory {
        rosbag_io::std_msgs::Header header;
        std::vector<TrajectoryPoint> points;
    };

    struct GridCells {
        rosbag_io::std_msgs::Header header;
        float cell_width;
        float cell_height;
        std::vector<rosbag_io::geometry_msgs::Point> cells;
    };

    struct MapMetaData {
        rosbag_io::builtin_interfaces::Time map_load_time;
        float resolution;
        uint32_t width;
        uint32_t height;
        rosbag_io::geometry_msgs::Pose origin;
    };

    struct OccupancyGrid {
        rosbag_io::std_msgs::Header header;
        MapMetaData info;
        std::vector<int8_t> data;
    };

    struct Odometry {
        rosbag_io::std_msgs::Header header;
        std::string child_frame_id;
        rosbag_io::geometry_msgs::PoseWithCovariance pose;
        rosbag_io::geometry_msgs::TwistWithCovariance twist;
    };

    struct Path {
        rosbag_io::std_msgs::Header header;
        std::vector<rosbag_io::geometry_msgs::PoseStamped> poses;
    };

    struct Goals {
        rosbag_io::std_msgs::Header header;
        std::vector<rosbag_io::geometry_msgs::PoseStamped> goals;
    };

}// namespace rosbag_io::nav_msgs

namespace rosbag_io::rcl_interfaces {

    struct LoggerLevel {
        static constexpr uint8_t LOG_LEVEL_UNKNOWN = 0;
        static constexpr uint8_t LOG_LEVEL_DEBUG = 10;
        static constexpr uint8_t LOG_LEVEL_INFO = 20;
        static constexpr uint8_t LOG_LEVEL_WARN = 30;
        static constexpr uint8_t LOG_LEVEL_ERROR = 40;
        static constexpr uint8_t LOG_LEVEL_FATAL = 50;

        std::string name;
        uint32_t level;
    };

    struct FloatingPointRange {
        double from_value;
        double to_value;
        double step;
    };

    struct IntegerRange {
        int64_t from_value;
        int64_t to_value;
        uint64_t step;
    };

    struct ParameterDescriptor {
        std::string name;
        uint8_t type;
        std::string description;
        std::string additional_constraints;
        bool read_only;
        bool dynamic_typing;
        std::vector<FloatingPointRange> floating_point_range;
        std::vector<IntegerRange> integer_range;
    };

    struct ParameterEventDescriptors {
        std::vector<ParameterDescriptor> new_parameters;
        std::vector<ParameterDescriptor> changed_parameters;
        std::vector<ParameterDescriptor> deleted_parameters;
    };

    struct SetLoggerLevelsResult {
        bool successful;
        std::string reason;
    };

    struct ParameterValue {
        uint8_t type;
        bool bool_value;
        int64_t integer_value;
        double double_value;
        std::string string_value;
        std::vector<uint8_t> byte_array_value;
        std::vector<bool> bool_array_value;
        std::vector<int64_t> integer_array_value;
        std::vector<double> double_array_value;
        std::vector<std::string> string_array_value;
    };

    struct Parameter {
        std::string name;
        ParameterValue value;
    };

    struct ParameterEvent {
        rosbag_io::builtin_interfaces::Time stamp;
        std::string node;
        std::vector<Parameter> new_parameters;
        std::vector<Parameter> changed_parameters;
        std::vector<Parameter> deleted_parameters;
    };

    struct ListParametersResult {
        std::vector<std::string> names;
        std::vector<std::string> prefixes;
    };

    struct SetParametersResult {
        bool successful;
        std::string reason;
    };

    struct ParameterType {
        static constexpr uint8_t PARAMETER_NOT_SET = 0;
        static constexpr uint8_t PARAMETER_BOOL = 1;
        static constexpr uint8_t PARAMETER_INTEGER = 2;
        static constexpr uint8_t PARAMETER_DOUBLE = 3;
        static constexpr uint8_t PARAMETER_STRING = 4;
        static constexpr uint8_t PARAMETER_BYTE_ARRAY = 5;
        static constexpr uint8_t PARAMETER_BOOL_ARRAY = 6;
        static constexpr uint8_t PARAMETER_INTEGER_ARRAY = 7;
        static constexpr uint8_t PARAMETER_DOUBLE_ARRAY = 8;
        static constexpr uint8_t PARAMETER_STRING_ARRAY = 9;

        uint8_t structure_needs_at_least_one_member;
    };

    struct Log {
        static constexpr uint8_t DEBUG = 10;
        static constexpr uint8_t INFO = 20;
        static constexpr uint8_t WARN = 30;
        static constexpr uint8_t ERROR = 40;
        static constexpr uint8_t FATAL = 50;

        rosbag_io::builtin_interfaces::Time stamp;
        uint8_t level;
        std::string name;
        std::string msg;
        std::string file;
        std::string function;
        uint32_t line;
    };

}// namespace rosbag_io::rcl_interfaces

namespace rosbag_io::rosgraph_msgs {

    struct Clock {
        rosbag_io::builtin_interfaces::Time clock;
    };

}// namespace rosbag_io::rosgraph_msgs

namespace rosbag_io::sensor_msgs {

    struct Range {
        static constexpr uint8_t ULTRASOUND = 0;
        static constexpr uint8_t INFRARED = 1;

        rosbag_io::std_msgs::Header header;
        uint8_t radiation_type;
        float field_of_view;
        float min_range;
        float max_range;
        float range;
        float variance;
    };

    struct LaserEcho {
        std::vector<float> echoes;
    };

    struct RelativeHumidity {
        rosbag_io::std_msgs::Header header;
        double relative_humidity;
        double variance;
    };

    struct ChannelFloat32 {
        std::string name;
        std::vector<float> values;
    };

    struct PointCloud {
        rosbag_io::std_msgs::Header header;
        std::vector<rosbag_io::geometry_msgs::Point32> points;
        std::vector<ChannelFloat32> channels;
    };

    struct MultiDOFJointState {
        rosbag_io::std_msgs::Header header;
        std::vector<std::string> joint_names;
        std::vector<rosbag_io::geometry_msgs::Transform> transforms;
        std::vector<rosbag_io::geometry_msgs::Twist> twist;
        std::vector<rosbag_io::geometry_msgs::Wrench> wrench;
    };

    struct CompressedImage {
        rosbag_io::std_msgs::Header header;
        std::string format;
        std::vector<uint8_t> data;
    };

    struct PointField {
        static constexpr uint8_t INT8 = 1;
        static constexpr uint8_t UINT8 = 2;
        static constexpr uint8_t INT16 = 3;
        static constexpr uint8_t UINT16 = 4;
        static constexpr uint8_t INT32 = 5;
        static constexpr uint8_t UINT32 = 6;
        static constexpr uint8_t FLOAT32 = 7;
        static constexpr uint8_t FLOAT64 = 8;
        static constexpr uint8_t INT64 = 9;
        static constexpr uint8_t UINT64 = 10;
        static constexpr uint8_t BOOL = 11;

        std::string name;
        uint32_t offset;
        uint8_t datatype;
        uint32_t count;
    };

    struct Joy {
        rosbag_io::std_msgs::Header header;
        std::vector<float> axes;
        std::vector<int32_t> buttons;
    };

    struct JoyFeedback {
        static constexpr uint8_t TYPE_LED = 0;
        static constexpr uint8_t TYPE_RUMBLE = 1;
        static constexpr uint8_t TYPE_BUZZER = 2;

        uint8_t type;
        uint8_t id;
        float intensity;
    };

    struct JoyFeedbackArray {
        std::vector<JoyFeedback> array;
    };

    struct FluidPressure {
        rosbag_io::std_msgs::Header header;
        double fluid_pressure;
        double variance;
    };

    struct LaserScan {
        rosbag_io::std_msgs::Header header;
        float angle_min;
        float angle_max;
        float angle_increment;
        float time_increment;
        float scan_time;
        float range_min;
        float range_max;
        std::vector<float> ranges;
        std::vector<float> intensities;
    };

    struct RegionOfInterest {
        uint32_t x_offset;
        uint32_t y_offset;
        uint32_t height;
        uint32_t width;
        bool do_rectify;
    };

    struct Imu {
        rosbag_io::std_msgs::Header header;
        rosbag_io::geometry_msgs::Quaternion orientation;
        std::array<double, 9> orientation_covariance;
        rosbag_io::geometry_msgs::Vector3 angular_velocity;
        std::array<double, 9> angular_velocity_covariance;
        rosbag_io::geometry_msgs::Vector3 linear_acceleration;
        std::array<double, 9> linear_acceleration_covariance;
    };

    struct Illuminance {
        rosbag_io::std_msgs::Header header;
        double illuminance;
        double variance;
    };

    struct MagneticField {
        rosbag_io::std_msgs::Header header;
        rosbag_io::geometry_msgs::Vector3 magnetic_field;
        std::array<double, 9> magnetic_field_covariance;
    };

    struct CameraInfo {
        rosbag_io::std_msgs::Header header;
        uint32_t height;
        uint32_t width;
        std::string distortion_model;
        std::vector<double> d;
        std::array<double, 9> k;
        std::array<double, 9> r;
        std::array<double, 12> p;
        uint32_t binning_x;
        uint32_t binning_y;
        RegionOfInterest roi;
    };

    struct MultiEchoLaserScan {
        rosbag_io::std_msgs::Header header;
        float angle_min;
        float angle_max;
        float angle_increment;
        float time_increment;
        float scan_time;
        float range_min;
        float range_max;
        std::vector<LaserEcho> ranges;
        std::vector<LaserEcho> intensities;
    };

    struct TimeReference {
        rosbag_io::std_msgs::Header header;
        rosbag_io::builtin_interfaces::Time time_ref;
        std::string source;
    };

    struct Image {
        rosbag_io::std_msgs::Header header;
        uint32_t height;
        uint32_t width;
        std::string encoding;
        uint8_t is_bigendian;
        uint32_t step;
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

        int8_t status;
        uint16_t service;
    };

    struct NavSatFix {
        static constexpr uint8_t COVARIANCE_TYPE_UNKNOWN = 0;
        static constexpr uint8_t COVARIANCE_TYPE_APPROXIMATED = 1;
        static constexpr uint8_t COVARIANCE_TYPE_DIAGONAL_KNOWN = 2;
        static constexpr uint8_t COVARIANCE_TYPE_KNOWN = 3;

        rosbag_io::std_msgs::Header header;
        NavSatStatus status;
        double latitude;
        double longitude;
        double altitude;
        std::array<double, 9> position_covariance;
        uint8_t position_covariance_type;
    };

    struct BatteryState {
        static constexpr uint8_t POWER_SUPPLY_STATUS_UNKNOWN = 0;
        static constexpr uint8_t POWER_SUPPLY_STATUS_CHARGING = 1;
        static constexpr uint8_t POWER_SUPPLY_STATUS_DISCHARGING = 2;
        static constexpr uint8_t POWER_SUPPLY_STATUS_NOT_CHARGING = 3;
        static constexpr uint8_t POWER_SUPPLY_STATUS_FULL = 4;
        static constexpr uint8_t POWER_SUPPLY_HEALTH_UNKNOWN = 0;
        static constexpr uint8_t POWER_SUPPLY_HEALTH_GOOD = 1;
        static constexpr uint8_t POWER_SUPPLY_HEALTH_OVERHEAT = 2;
        static constexpr uint8_t POWER_SUPPLY_HEALTH_DEAD = 3;
        static constexpr uint8_t POWER_SUPPLY_HEALTH_OVERVOLTAGE = 4;
        static constexpr uint8_t POWER_SUPPLY_HEALTH_UNSPEC_FAILURE = 5;
        static constexpr uint8_t POWER_SUPPLY_HEALTH_COLD = 6;
        static constexpr uint8_t POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE = 7;
        static constexpr uint8_t POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE = 8;
        static constexpr uint8_t POWER_SUPPLY_TECHNOLOGY_UNKNOWN = 0;
        static constexpr uint8_t POWER_SUPPLY_TECHNOLOGY_NIMH = 1;
        static constexpr uint8_t POWER_SUPPLY_TECHNOLOGY_LION = 2;
        static constexpr uint8_t POWER_SUPPLY_TECHNOLOGY_LIPO = 3;
        static constexpr uint8_t POWER_SUPPLY_TECHNOLOGY_LIFE = 4;
        static constexpr uint8_t POWER_SUPPLY_TECHNOLOGY_NICD = 5;
        static constexpr uint8_t POWER_SUPPLY_TECHNOLOGY_LIMN = 6;
        static constexpr uint8_t POWER_SUPPLY_TECHNOLOGY_TERNARY = 7;
        static constexpr uint8_t POWER_SUPPLY_TECHNOLOGY_VRLA = 8;

        rosbag_io::std_msgs::Header header;
        float voltage;
        float temperature;
        float current;
        float charge;
        float capacity;
        float design_capacity;
        float percentage;
        uint8_t power_supply_status;
        uint8_t power_supply_health;
        uint8_t power_supply_technology;
        bool present;
        std::vector<float> cell_voltage;
        std::vector<float> cell_temperature;
        std::string location;
        std::string serial_number;
    };

    struct Temperature {
        rosbag_io::std_msgs::Header header;
        double temperature;
        double variance;
    };

    struct PointCloud2 {
        rosbag_io::std_msgs::Header header;
        uint32_t height;
        uint32_t width;
        std::vector<PointField> fields;
        bool is_bigendian;
        uint32_t point_step;
        uint32_t row_step;
        std::vector<uint8_t> data;
        bool is_dense;
    };

    struct JointState {
        rosbag_io::std_msgs::Header header;
        std::vector<std::string> name;
        std::vector<double> position;
        std::vector<double> velocity;
        std::vector<double> effort;
    };

}// namespace rosbag_io::sensor_msgs

namespace rosbag_io::service_msgs {

    struct ServiceEventInfo {
        static constexpr uint8_t REQUEST_SENT = 0;
        static constexpr uint8_t REQUEST_RECEIVED = 1;
        static constexpr uint8_t RESPONSE_SENT = 2;
        static constexpr uint8_t RESPONSE_RECEIVED = 3;

        uint8_t event_type;
        rosbag_io::builtin_interfaces::Time stamp;
        std::array<char, 16> client_gid;
        int64_t sequence_number;
    };

}// namespace rosbag_io::service_msgs

namespace rosbag_io::shape_msgs {

    struct SolidPrimitive {
        static constexpr uint8_t BOX = 1;
        static constexpr uint8_t SPHERE = 2;
        static constexpr uint8_t CYLINDER = 3;
        static constexpr uint8_t CONE = 4;
        static constexpr uint8_t PRISM = 5;
        static constexpr uint8_t BOX_X = 0;
        static constexpr uint8_t BOX_Y = 1;
        static constexpr uint8_t BOX_Z = 2;
        static constexpr uint8_t SPHERE_RADIUS = 0;
        static constexpr uint8_t CYLINDER_HEIGHT = 0;
        static constexpr uint8_t CYLINDER_RADIUS = 1;
        static constexpr uint8_t CONE_HEIGHT = 0;
        static constexpr uint8_t CONE_RADIUS = 1;
        static constexpr uint8_t PRISM_HEIGHT = 0;

        uint8_t type;
        std::vector<double> dimensions;
        rosbag_io::geometry_msgs::Polygon polygon;
    };

    struct Plane {
        std::array<double, 4> coef;
    };

    struct MeshTriangle {
        std::array<uint32_t, 3> vertex_indices;
    };

    struct Mesh {
        std::vector<MeshTriangle> triangles;
        std::vector<rosbag_io::geometry_msgs::Point> vertices;
    };

}// namespace rosbag_io::shape_msgs

namespace rosbag_io::statistics_msgs {

    struct StatisticDataType {
        static constexpr uint8_t STATISTICS_DATA_TYPE_UNINITIALIZED = 0;
        static constexpr uint8_t STATISTICS_DATA_TYPE_AVERAGE = 1;
        static constexpr uint8_t STATISTICS_DATA_TYPE_MINIMUM = 2;
        static constexpr uint8_t STATISTICS_DATA_TYPE_MAXIMUM = 3;
        static constexpr uint8_t STATISTICS_DATA_TYPE_STDDEV = 4;
        static constexpr uint8_t STATISTICS_DATA_TYPE_SAMPLE_COUNT = 5;

        uint8_t structure_needs_at_least_one_member;
    };

    struct StatisticDataPoint {
        uint8_t data_type;
        double data;
    };

    struct MetricsMessage {
        std::string measurement_source_name;
        std::string metrics_source;
        std::string unit;
        rosbag_io::builtin_interfaces::Time window_start;
        rosbag_io::builtin_interfaces::Time window_stop;
        std::vector<StatisticDataPoint> statistics;
    };

}// namespace rosbag_io::statistics_msgs

namespace rosbag_io::stereo_msgs {

    struct DisparityImage {
        rosbag_io::std_msgs::Header header;
        rosbag_io::sensor_msgs::Image image;
        float f;
        float t;
        rosbag_io::sensor_msgs::RegionOfInterest valid_window;
        float min_disparity;
        float max_disparity;
        float delta_d;
    };

}// namespace rosbag_io::stereo_msgs

namespace rosbag_io::test_msgs {

    struct Builtins {
        rosbag_io::builtin_interfaces::Duration duration_value;
        rosbag_io::builtin_interfaces::Time time_value;
    };

}// namespace rosbag_io::test_msgs

namespace rosbag_io::tf2_msgs {

    struct TFMessage {
        std::vector<rosbag_io::geometry_msgs::TransformStamped> transforms;
    };

    struct TF2Error {
        static constexpr uint8_t NO_ERROR = 0;
        static constexpr uint8_t LOOKUP_ERROR = 1;
        static constexpr uint8_t CONNECTIVITY_ERROR = 2;
        static constexpr uint8_t EXTRAPOLATION_ERROR = 3;
        static constexpr uint8_t INVALID_ARGUMENT_ERROR = 4;
        static constexpr uint8_t TIMEOUT_ERROR = 5;
        static constexpr uint8_t TRANSFORM_ERROR = 6;

        uint8_t error;
        std::string error_string;
    };

}// namespace rosbag_io::tf2_msgs

namespace rosbag_io::trajectory_msgs {

    struct MultiDOFJointTrajectoryPoint {
        std::vector<rosbag_io::geometry_msgs::Transform> transforms;
        std::vector<rosbag_io::geometry_msgs::Twist> velocities;
        std::vector<rosbag_io::geometry_msgs::Twist> accelerations;
        rosbag_io::builtin_interfaces::Duration time_from_start;
    };

    struct JointTrajectoryPoint {
        std::vector<double> positions;
        std::vector<double> velocities;
        std::vector<double> accelerations;
        std::vector<double> effort;
        rosbag_io::builtin_interfaces::Duration time_from_start;
    };

    struct JointTrajectory {
        rosbag_io::std_msgs::Header header;
        std::vector<std::string> joint_names;
        std::vector<JointTrajectoryPoint> points;
    };

    struct MultiDOFJointTrajectory {
        rosbag_io::std_msgs::Header header;
        std::vector<std::string> joint_names;
        std::vector<MultiDOFJointTrajectoryPoint> points;
    };

}// namespace rosbag_io::trajectory_msgs

namespace rosbag_io::type_description_interfaces {

    struct FieldType {
        static constexpr uint8_t FIELD_TYPE_NOT_SET = 0;
        static constexpr uint8_t FIELD_TYPE_NESTED_TYPE = 1;
        static constexpr uint8_t FIELD_TYPE_INT8 = 2;
        static constexpr uint8_t FIELD_TYPE_UINT8 = 3;
        static constexpr uint8_t FIELD_TYPE_INT16 = 4;
        static constexpr uint8_t FIELD_TYPE_UINT16 = 5;
        static constexpr uint8_t FIELD_TYPE_INT32 = 6;
        static constexpr uint8_t FIELD_TYPE_UINT32 = 7;
        static constexpr uint8_t FIELD_TYPE_INT64 = 8;
        static constexpr uint8_t FIELD_TYPE_UINT64 = 9;
        static constexpr uint8_t FIELD_TYPE_FLOAT = 10;
        static constexpr uint8_t FIELD_TYPE_DOUBLE = 11;
        static constexpr uint8_t FIELD_TYPE_LONG_DOUBLE = 12;
        static constexpr uint8_t FIELD_TYPE_CHAR = 13;
        static constexpr uint8_t FIELD_TYPE_WCHAR = 14;
        static constexpr uint8_t FIELD_TYPE_BOOLEAN = 15;
        static constexpr uint8_t FIELD_TYPE_BYTE = 16;
        static constexpr uint8_t FIELD_TYPE_STRING = 17;
        static constexpr uint8_t FIELD_TYPE_WSTRING = 18;
        static constexpr uint8_t FIELD_TYPE_FIXED_STRING = 19;
        static constexpr uint8_t FIELD_TYPE_FIXED_WSTRING = 20;
        static constexpr uint8_t FIELD_TYPE_BOUNDED_STRING = 21;
        static constexpr uint8_t FIELD_TYPE_BOUNDED_WSTRING = 22;
        static constexpr uint8_t FIELD_TYPE_NESTED_TYPE_ARRAY = 49;
        static constexpr uint8_t FIELD_TYPE_INT8_ARRAY = 50;
        static constexpr uint8_t FIELD_TYPE_UINT8_ARRAY = 51;
        static constexpr uint8_t FIELD_TYPE_INT16_ARRAY = 52;
        static constexpr uint8_t FIELD_TYPE_UINT16_ARRAY = 53;
        static constexpr uint8_t FIELD_TYPE_INT32_ARRAY = 54;
        static constexpr uint8_t FIELD_TYPE_UINT32_ARRAY = 55;
        static constexpr uint8_t FIELD_TYPE_INT64_ARRAY = 56;
        static constexpr uint8_t FIELD_TYPE_UINT64_ARRAY = 57;
        static constexpr uint8_t FIELD_TYPE_FLOAT_ARRAY = 58;
        static constexpr uint8_t FIELD_TYPE_DOUBLE_ARRAY = 59;
        static constexpr uint8_t FIELD_TYPE_LONG_DOUBLE_ARRAY = 60;
        static constexpr uint8_t FIELD_TYPE_CHAR_ARRAY = 61;
        static constexpr uint8_t FIELD_TYPE_WCHAR_ARRAY = 62;
        static constexpr uint8_t FIELD_TYPE_BOOLEAN_ARRAY = 63;
        static constexpr uint8_t FIELD_TYPE_BYTE_ARRAY = 64;
        static constexpr uint8_t FIELD_TYPE_STRING_ARRAY = 65;
        static constexpr uint8_t FIELD_TYPE_WSTRING_ARRAY = 66;
        static constexpr uint8_t FIELD_TYPE_FIXED_STRING_ARRAY = 67;
        static constexpr uint8_t FIELD_TYPE_FIXED_WSTRING_ARRAY = 68;
        static constexpr uint8_t FIELD_TYPE_BOUNDED_STRING_ARRAY = 69;
        static constexpr uint8_t FIELD_TYPE_BOUNDED_WSTRING_ARRAY = 70;
        static constexpr uint8_t FIELD_TYPE_NESTED_TYPE_BOUNDED_SEQUENCE = 97;
        static constexpr uint8_t FIELD_TYPE_INT8_BOUNDED_SEQUENCE = 98;
        static constexpr uint8_t FIELD_TYPE_UINT8_BOUNDED_SEQUENCE = 99;
        static constexpr uint8_t FIELD_TYPE_INT16_BOUNDED_SEQUENCE = 100;
        static constexpr uint8_t FIELD_TYPE_UINT16_BOUNDED_SEQUENCE = 101;
        static constexpr uint8_t FIELD_TYPE_INT32_BOUNDED_SEQUENCE = 102;
        static constexpr uint8_t FIELD_TYPE_UINT32_BOUNDED_SEQUENCE = 103;
        static constexpr uint8_t FIELD_TYPE_INT64_BOUNDED_SEQUENCE = 104;
        static constexpr uint8_t FIELD_TYPE_UINT64_BOUNDED_SEQUENCE = 105;
        static constexpr uint8_t FIELD_TYPE_FLOAT_BOUNDED_SEQUENCE = 106;
        static constexpr uint8_t FIELD_TYPE_DOUBLE_BOUNDED_SEQUENCE = 107;
        static constexpr uint8_t FIELD_TYPE_LONG_DOUBLE_BOUNDED_SEQUENCE = 108;
        static constexpr uint8_t FIELD_TYPE_CHAR_BOUNDED_SEQUENCE = 109;
        static constexpr uint8_t FIELD_TYPE_WCHAR_BOUNDED_SEQUENCE = 110;
        static constexpr uint8_t FIELD_TYPE_BOOLEAN_BOUNDED_SEQUENCE = 111;
        static constexpr uint8_t FIELD_TYPE_BYTE_BOUNDED_SEQUENCE = 112;
        static constexpr uint8_t FIELD_TYPE_STRING_BOUNDED_SEQUENCE = 113;
        static constexpr uint8_t FIELD_TYPE_WSTRING_BOUNDED_SEQUENCE = 114;
        static constexpr uint8_t FIELD_TYPE_FIXED_STRING_BOUNDED_SEQUENCE = 115;
        static constexpr uint8_t FIELD_TYPE_FIXED_WSTRING_BOUNDED_SEQUENCE = 116;
        static constexpr uint8_t FIELD_TYPE_BOUNDED_STRING_BOUNDED_SEQUENCE = 117;
        static constexpr uint8_t FIELD_TYPE_BOUNDED_WSTRING_BOUNDED_SEQUENCE = 118;
        static constexpr uint8_t FIELD_TYPE_NESTED_TYPE_UNBOUNDED_SEQUENCE = 145;
        static constexpr uint8_t FIELD_TYPE_INT8_UNBOUNDED_SEQUENCE = 146;
        static constexpr uint8_t FIELD_TYPE_UINT8_UNBOUNDED_SEQUENCE = 147;
        static constexpr uint8_t FIELD_TYPE_INT16_UNBOUNDED_SEQUENCE = 148;
        static constexpr uint8_t FIELD_TYPE_UINT16_UNBOUNDED_SEQUENCE = 149;
        static constexpr uint8_t FIELD_TYPE_INT32_UNBOUNDED_SEQUENCE = 150;
        static constexpr uint8_t FIELD_TYPE_UINT32_UNBOUNDED_SEQUENCE = 151;
        static constexpr uint8_t FIELD_TYPE_INT64_UNBOUNDED_SEQUENCE = 152;
        static constexpr uint8_t FIELD_TYPE_UINT64_UNBOUNDED_SEQUENCE = 153;
        static constexpr uint8_t FIELD_TYPE_FLOAT_UNBOUNDED_SEQUENCE = 154;
        static constexpr uint8_t FIELD_TYPE_DOUBLE_UNBOUNDED_SEQUENCE = 155;
        static constexpr uint8_t FIELD_TYPE_LONG_DOUBLE_UNBOUNDED_SEQUENCE = 156;
        static constexpr uint8_t FIELD_TYPE_CHAR_UNBOUNDED_SEQUENCE = 157;
        static constexpr uint8_t FIELD_TYPE_WCHAR_UNBOUNDED_SEQUENCE = 158;
        static constexpr uint8_t FIELD_TYPE_BOOLEAN_UNBOUNDED_SEQUENCE = 159;
        static constexpr uint8_t FIELD_TYPE_BYTE_UNBOUNDED_SEQUENCE = 160;
        static constexpr uint8_t FIELD_TYPE_STRING_UNBOUNDED_SEQUENCE = 161;
        static constexpr uint8_t FIELD_TYPE_WSTRING_UNBOUNDED_SEQUENCE = 162;
        static constexpr uint8_t FIELD_TYPE_FIXED_STRING_UNBOUNDED_SEQUENCE = 163;
        static constexpr uint8_t FIELD_TYPE_FIXED_WSTRING_UNBOUNDED_SEQUENCE = 164;
        static constexpr uint8_t FIELD_TYPE_BOUNDED_STRING_UNBOUNDED_SEQUENCE = 165;
        static constexpr uint8_t FIELD_TYPE_BOUNDED_WSTRING_UNBOUNDED_SEQUENCE = 166;

        uint8_t type_id;
        uint64_t capacity;
        uint64_t string_capacity;
        std::string nested_type_name;
    };

    struct Field {
        std::string name;
        FieldType type;
        std::string default_value;
    };

    struct IndividualTypeDescription {
        std::string type_name;
        std::vector<Field> fields;
    };

    struct TypeSource {
        std::string type_name;
        std::string encoding;
        std::string raw_file_contents;
    };

    struct KeyValue {
        std::string key;
        std::string value;
    };

    struct TypeDescription {
        IndividualTypeDescription type_description;
        std::vector<IndividualTypeDescription> referenced_type_descriptions;
    };

}// namespace rosbag_io::type_description_interfaces

namespace rosbag_io::visualization_msgs {

    struct MenuEntry {
        static constexpr uint8_t FEEDBACK = 0;
        static constexpr uint8_t ROSRUN = 1;
        static constexpr uint8_t ROSLAUNCH = 2;

        uint32_t id;
        uint32_t parent_id;
        std::string title;
        std::string command;
        uint8_t command_type;
    };

    struct UVCoordinate {
        float u;
        float v;
    };

    struct MeshFile {
        std::string filename;
        std::vector<uint8_t> data;
    };

    struct Marker {
        static constexpr int32_t ARROW = 0;
        static constexpr int32_t CUBE = 1;
        static constexpr int32_t SPHERE = 2;
        static constexpr int32_t CYLINDER = 3;
        static constexpr int32_t LINE_STRIP = 4;
        static constexpr int32_t LINE_LIST = 5;
        static constexpr int32_t CUBE_LIST = 6;
        static constexpr int32_t SPHERE_LIST = 7;
        static constexpr int32_t POINTS = 8;
        static constexpr int32_t TEXT_VIEW_FACING = 9;
        static constexpr int32_t MESH_RESOURCE = 10;
        static constexpr int32_t TRIANGLE_LIST = 11;
        static constexpr int32_t ARROW_STRIP = 12;
        static constexpr int32_t ADD = 0;
        static constexpr int32_t MODIFY = 0;
        static constexpr int32_t DELETE = 2;
        static constexpr int32_t DELETEALL = 3;

        rosbag_io::std_msgs::Header header;
        std::string ns;
        int32_t id;
        int32_t type;
        int32_t action;
        rosbag_io::geometry_msgs::Pose pose;
        rosbag_io::geometry_msgs::Vector3 scale;
        rosbag_io::std_msgs::ColorRGBA color;
        rosbag_io::builtin_interfaces::Duration lifetime;
        bool frame_locked;
        std::vector<rosbag_io::geometry_msgs::Point> points;
        std::vector<rosbag_io::std_msgs::ColorRGBA> colors;
        std::string texture_resource;
        rosbag_io::sensor_msgs::CompressedImage texture;
        std::vector<UVCoordinate> uv_coordinates;
        std::string text;
        std::string mesh_resource;
        MeshFile mesh_file;
        bool mesh_use_embedded_materials;
    };

    struct InteractiveMarkerControl {
        static constexpr uint8_t INHERIT = 0;
        static constexpr uint8_t FIXED = 1;
        static constexpr uint8_t VIEW_FACING = 2;
        static constexpr uint8_t NONE = 0;
        static constexpr uint8_t MENU = 1;
        static constexpr uint8_t BUTTON = 2;
        static constexpr uint8_t MOVE_AXIS = 3;
        static constexpr uint8_t MOVE_PLANE = 4;
        static constexpr uint8_t ROTATE_AXIS = 5;
        static constexpr uint8_t MOVE_ROTATE = 6;
        static constexpr uint8_t MOVE_3D = 7;
        static constexpr uint8_t ROTATE_3D = 8;
        static constexpr uint8_t MOVE_ROTATE_3D = 9;

        std::string name;
        rosbag_io::geometry_msgs::Quaternion orientation;
        uint8_t orientation_mode;
        uint8_t interaction_mode;
        bool always_visible;
        std::vector<Marker> markers;
        bool independent_marker_orientation;
        std::string description;
    };

    struct InteractiveMarker {
        rosbag_io::std_msgs::Header header;
        rosbag_io::geometry_msgs::Pose pose;
        std::string name;
        std::string description;
        float scale;
        std::vector<MenuEntry> menu_entries;
        std::vector<InteractiveMarkerControl> controls;
    };

    struct InteractiveMarkerPose {
        rosbag_io::std_msgs::Header header;
        rosbag_io::geometry_msgs::Pose pose;
        std::string name;
    };

    struct InteractiveMarkerUpdate {
        static constexpr uint8_t KEEP_ALIVE = 0;
        static constexpr uint8_t UPDATE = 1;

        std::string server_id;
        uint64_t seq_num;
        uint8_t type;
        std::vector<InteractiveMarker> markers;
        std::vector<InteractiveMarkerPose> poses;
        std::vector<std::string> erases;
    };

    struct ImageMarker {
        static constexpr int32_t CIRCLE = 0;
        static constexpr int32_t LINE_STRIP = 1;
        static constexpr int32_t LINE_LIST = 2;
        static constexpr int32_t POLYGON = 3;
        static constexpr int32_t POINTS = 4;
        static constexpr int32_t ADD = 0;
        static constexpr int32_t REMOVE = 1;

        rosbag_io::std_msgs::Header header;
        std::string ns;
        int32_t id;
        int32_t type;
        int32_t action;
        rosbag_io::geometry_msgs::Point position;
        float scale;
        rosbag_io::std_msgs::ColorRGBA outline_color;
        uint8_t filled;
        rosbag_io::std_msgs::ColorRGBA fill_color;
        rosbag_io::builtin_interfaces::Duration lifetime;
        std::vector<rosbag_io::geometry_msgs::Point> points;
        std::vector<rosbag_io::std_msgs::ColorRGBA> outline_colors;
    };

    struct InteractiveMarkerFeedback {
        static constexpr uint8_t KEEP_ALIVE = 0;
        static constexpr uint8_t POSE_UPDATE = 1;
        static constexpr uint8_t MENU_SELECT = 2;
        static constexpr uint8_t BUTTON_CLICK = 3;
        static constexpr uint8_t MOUSE_DOWN = 4;
        static constexpr uint8_t MOUSE_UP = 5;

        rosbag_io::std_msgs::Header header;
        std::string client_id;
        std::string marker_name;
        std::string control_name;
        uint8_t event_type;
        rosbag_io::geometry_msgs::Pose pose;
        uint32_t menu_entry_id;
        rosbag_io::geometry_msgs::Point mouse_point;
        bool mouse_point_valid;
    };

    struct MarkerArray {
        std::vector<Marker> markers;
    };

    struct InteractiveMarkerInit {
        std::string server_id;
        uint64_t seq_num;
        std::vector<InteractiveMarker> markers;
    };

}// namespace rosbag_io::visualization_msgs
