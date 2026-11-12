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

namespace rosbag_io::ros {

    struct Time {
        uint32_t sec;
        uint32_t nsec;
    };

    struct Duration {
        int32_t sec;
        int32_t nsec;
    };

    struct Header {
        uint32_t seq;
        Time stamp;
        std::string frame_id;
    };

}// namespace rosbag_io::ros

namespace rosbag_io::std_msgs {

    struct MultiArrayDimension {
        std::string label;
        uint32_t size;
        uint32_t stride;
    };

    struct MultiArrayLayout {
        std::vector<rosbag_io::std_msgs::MultiArrayDimension> dim;
        uint32_t data_offset;
    };

    struct Int8MultiArray {
        rosbag_io::std_msgs::MultiArrayLayout layout;
        std::vector<int8_t> data;
    };

    struct Byte {
        uint8_t data;
    };

    struct Int64MultiArray {
        rosbag_io::std_msgs::MultiArrayLayout layout;
        std::vector<int64_t> data;
    };

    struct Empty {
        uint8_t structure_needs_at_least_one_member;
    };

    struct UInt8MultiArray {
        rosbag_io::std_msgs::MultiArrayLayout layout;
        std::vector<uint8_t> data;
    };

    struct Float32MultiArray {
        rosbag_io::std_msgs::MultiArrayLayout layout;
        std::vector<float> data;
    };

    struct Float32 {
        float data;
    };

    struct UInt32MultiArray {
        rosbag_io::std_msgs::MultiArrayLayout layout;
        std::vector<uint32_t> data;
    };

    struct UInt16MultiArray {
        rosbag_io::std_msgs::MultiArrayLayout layout;
        std::vector<uint16_t> data;
    };

    struct ByteMultiArray {
        rosbag_io::std_msgs::MultiArrayLayout layout;
        std::vector<uint8_t> data;
    };

    struct Int8 {
        int8_t data;
    };

    struct Int16MultiArray {
        rosbag_io::std_msgs::MultiArrayLayout layout;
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
        rosbag_io::std_msgs::MultiArrayLayout layout;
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
        rosbag_io::std_msgs::MultiArrayLayout layout;
        std::vector<int32_t> data;
    };

    struct UInt64MultiArray {
        rosbag_io::std_msgs::MultiArrayLayout layout;
        std::vector<uint64_t> data;
    };

    struct Char {
        char data;
    };

    struct Int64 {
        int64_t data;
    };

    struct Header {
        uint32_t seq;
        rosbag_io::ros::Time stamp;
        std::string frame_id;
    };

    struct Time {
        rosbag_io::ros::Time data;
    };

    struct Duration {
        rosbag_io::ros::Duration data;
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

namespace rosbag_io::actionlib_msgs {

    struct GoalID {
        rosbag_io::ros::Time stamp;
        std::string id;
    };

    struct GoalStatus {
        static constexpr uint8_t PENDING = 0;
        static constexpr uint8_t ACTIVE = 1;
        static constexpr uint8_t PREEMPTED = 2;
        static constexpr uint8_t SUCCEEDED = 3;
        static constexpr uint8_t ABORTED = 4;
        static constexpr uint8_t REJECTED = 5;
        static constexpr uint8_t PREEMPTING = 6;
        static constexpr uint8_t RECALLING = 7;
        static constexpr uint8_t RECALLED = 8;
        static constexpr uint8_t LOST = 9;

        GoalID goal_id;
        uint8_t status;
        std::string text;
    };

    struct GoalStatusArray {
        rosbag_io::std_msgs::Header header;
        std::vector<GoalStatus> status_list;
    };

}// namespace rosbag_io::actionlib_msgs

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
        std::array<std::array<double, 36>, 36> covariance;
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

    struct Point32 {
        float x;
        float y;
        float z;
    };

    struct Polygon {
        std::vector<Point32> points;
    };

    struct PointStamped {
        rosbag_io::std_msgs::Header header;
        Point point;
    };

    struct Pose2D {
        double x;
        double y;
        double theta;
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
        std::array<std::array<double, 36>, 36> covariance;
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

    struct PoseWithCovariance {
        Pose pose;
        std::array<std::array<double, 36>, 36> covariance;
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

namespace rosbag_io::nav_msgs {

    struct GridCells {
        rosbag_io::std_msgs::Header header;
        float cell_width;
        float cell_height;
        std::vector<rosbag_io::geometry_msgs::Point> cells;
    };

    struct MapMetaData {
        rosbag_io::ros::Time map_load_time;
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

}// namespace rosbag_io::nav_msgs

namespace rosbag_io::rosgraph_msgs {

    struct Clock {
        rosbag_io::ros::Time clock;
    };

    struct TopicStatistics {
        std::string topic;
        std::string node_pub;
        std::string node_sub;
        rosbag_io::ros::Time window_start;
        rosbag_io::ros::Time window_stop;
        int32_t delivered_msgs;
        int32_t dropped_msgs;
        int32_t traffic;
        rosbag_io::ros::Duration period_mean;
        rosbag_io::ros::Duration period_stddev;
        rosbag_io::ros::Duration period_max;
        rosbag_io::ros::Duration stamp_age_mean;
        rosbag_io::ros::Duration stamp_age_stddev;
        rosbag_io::ros::Duration stamp_age_max;
    };

    struct Log {
        static constexpr uint8_t DEBUG = 1;
        static constexpr uint8_t INFO = 2;
        static constexpr uint8_t WARN = 4;
        static constexpr uint8_t ERROR = 8;
        static constexpr uint8_t FATAL = 16;

        rosbag_io::std_msgs::Header header;
        uint8_t level;
        std::string name;
        std::string msg;
        std::string file;
        std::string function;
        uint32_t line;
        std::vector<std::string> topics;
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
        std::array<std::array<double, 9>, 9> orientation_covariance;
        rosbag_io::geometry_msgs::Vector3 angular_velocity;
        std::array<std::array<double, 9>, 9> angular_velocity_covariance;
        rosbag_io::geometry_msgs::Vector3 linear_acceleration;
        std::array<std::array<double, 9>, 9> linear_acceleration_covariance;
    };

    struct Illuminance {
        rosbag_io::std_msgs::Header header;
        double illuminance;
        double variance;
    };

    struct MagneticField {
        rosbag_io::std_msgs::Header header;
        rosbag_io::geometry_msgs::Vector3 magnetic_field;
        std::array<std::array<double, 9>, 9> magnetic_field_covariance;
    };

    struct CameraInfo {
        rosbag_io::std_msgs::Header header;
        uint32_t height;
        uint32_t width;
        std::string distortion_model;
        std::vector<double> D;
        std::array<std::array<double, 9>, 9> K;
        std::array<std::array<double, 9>, 9> R;
        std::array<std::array<double, 12>, 12> P;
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
        rosbag_io::ros::Time time_ref;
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
        static constexpr int8_t STATUS_NO_FIX = -1;
        static constexpr int8_t STATUS_FIX = 0;
        static constexpr int8_t STATUS_SBAS_FIX = 1;
        static constexpr int8_t STATUS_GBAS_FIX = 2;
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
        std::array<std::array<double, 9>, 9> position_covariance;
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

namespace rosbag_io::shape_msgs {

    struct SolidPrimitive {
        static constexpr uint8_t BOX = 1;
        static constexpr uint8_t SPHERE = 2;
        static constexpr uint8_t CYLINDER = 3;
        static constexpr uint8_t CONE = 4;
        static constexpr uint8_t BOX_X = 0;
        static constexpr uint8_t BOX_Y = 1;
        static constexpr uint8_t BOX_Z = 2;
        static constexpr uint8_t SPHERE_RADIUS = 0;
        static constexpr uint8_t CYLINDER_HEIGHT = 0;
        static constexpr uint8_t CYLINDER_RADIUS = 1;
        static constexpr uint8_t CONE_HEIGHT = 0;
        static constexpr uint8_t CONE_RADIUS = 1;

        uint8_t type;
        std::vector<double> dimensions;
    };

    struct Plane {
        std::array<std::array<double, 4>, 4> coef;
    };

    struct MeshTriangle {
        std::array<std::array<uint32_t, 3>, 3> vertex_indices;
    };

    struct Mesh {
        std::vector<MeshTriangle> triangles;
        std::vector<rosbag_io::geometry_msgs::Point> vertices;
    };

}// namespace rosbag_io::shape_msgs

namespace rosbag_io::stereo_msgs {

    struct DisparityImage {
        rosbag_io::std_msgs::Header header;
        rosbag_io::sensor_msgs::Image image;
        float f;
        float T;
        rosbag_io::sensor_msgs::RegionOfInterest valid_window;
        float min_disparity;
        float max_disparity;
        float delta_d;
    };

}// namespace rosbag_io::stereo_msgs

namespace rosbag_io::tf {

    struct tfMessage {
        std::vector<rosbag_io::geometry_msgs::TransformStamped> transforms;
    };

}// namespace rosbag_io::tf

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
        rosbag_io::ros::Duration time_from_start;
    };

    struct JointTrajectoryPoint {
        std::vector<double> positions;
        std::vector<double> velocities;
        std::vector<double> accelerations;
        std::vector<double> effort;
        rosbag_io::ros::Duration time_from_start;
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

    struct Marker {
        static constexpr uint8_t ARROW = 0;
        static constexpr uint8_t CUBE = 1;
        static constexpr uint8_t SPHERE = 2;
        static constexpr uint8_t CYLINDER = 3;
        static constexpr uint8_t LINE_STRIP = 4;
        static constexpr uint8_t LINE_LIST = 5;
        static constexpr uint8_t CUBE_LIST = 6;
        static constexpr uint8_t SPHERE_LIST = 7;
        static constexpr uint8_t POINTS = 8;
        static constexpr uint8_t TEXT_VIEW_FACING = 9;
        static constexpr uint8_t MESH_RESOURCE = 10;
        static constexpr uint8_t TRIANGLE_LIST = 11;
        static constexpr uint8_t ADD = 0;
        static constexpr uint8_t MODIFY = 0;
        static constexpr uint8_t DELETE = 2;
        static constexpr uint8_t DELETEALL = 3;

        rosbag_io::std_msgs::Header header;
        std::string ns;
        int32_t id;
        int32_t type;
        int32_t action;
        rosbag_io::geometry_msgs::Pose pose;
        rosbag_io::geometry_msgs::Vector3 scale;
        rosbag_io::std_msgs::ColorRGBA color;
        rosbag_io::ros::Duration lifetime;
        bool frame_locked;
        std::vector<rosbag_io::geometry_msgs::Point> points;
        std::vector<rosbag_io::std_msgs::ColorRGBA> colors;
        std::string text;
        std::string mesh_resource;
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
        static constexpr uint8_t CIRCLE = 0;
        static constexpr uint8_t LINE_STRIP = 1;
        static constexpr uint8_t LINE_LIST = 2;
        static constexpr uint8_t POLYGON = 3;
        static constexpr uint8_t POINTS = 4;
        static constexpr uint8_t ADD = 0;
        static constexpr uint8_t REMOVE = 1;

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
        rosbag_io::ros::Duration lifetime;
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
