/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/message/ros2_messages.hpp"
#include "rosbag_io/serialization/cdr_serialization.hpp"

// builtin_interfaces
CDR_CODEC(rosbag_io::builtin_interfaces::Time, sec, nanosec)
CDR_CODEC(rosbag_io::builtin_interfaces::Duration, sec, nanosec)

// unique_identifier_msgs
CDR_CODEC(rosbag_io::unique_identifier_msgs::UUID, uuid)

// test_interface_files
CDR_CODEC(rosbag_io::test_interface_files::BasicTypes, bool_value, byte_value, char_value, float32_value, float64_value, int8_value, uint8_value, int16_value, uint16_value, int32_value, uint32_value, int64_value, uint64_value)
CDR_CODEC(rosbag_io::test_interface_files::Constants, structure_needs_at_least_one_member)
CDR_CODEC(rosbag_io::test_interface_files::Defaults, bool_value, byte_value, char_value, float32_value, float64_value, int8_value, uint8_value, int16_value, uint16_value, int32_value, uint32_value, int64_value, uint64_value)
CDR_CODEC(rosbag_io::test_interface_files::BoundedSequences, bool_values, byte_values, char_values, float32_values, float64_values, int8_values, uint8_values, int16_values, uint16_values, int32_values, uint32_values, int64_values, uint64_values, string_values, basic_types_values, constants_values, defaults_values, bool_values_default, byte_values_default, char_values_default, float32_values_default, float64_values_default, int8_values_default, uint8_values_default, int16_values_default, uint16_values_default, int32_values_default, uint32_values_default, int64_values_default, uint64_values_default, string_values_default, alignment_check)
CDR_CODEC(rosbag_io::test_interface_files::Arrays, bool_values, byte_values, char_values, float32_values, float64_values, int8_values, uint8_values, int16_values, uint16_values, int32_values, uint32_values, int64_values, uint64_values, string_values, basic_types_values, constants_values, defaults_values, bool_values_default, byte_values_default, char_values_default, float32_values_default, float64_values_default, int8_values_default, uint8_values_default, int16_values_default, uint16_values_default, int32_values_default, uint32_values_default, int64_values_default, uint64_values_default, string_values_default, alignment_check)
CDR_CODEC(rosbag_io::test_interface_files::UnboundedSequences, bool_values, byte_values, char_values, float32_values, float64_values, int8_values, uint8_values, int16_values, uint16_values, int32_values, uint32_values, int64_values, uint64_values, string_values, basic_types_values, constants_values, defaults_values, bool_values_default, byte_values_default, char_values_default, float32_values_default, float64_values_default, int8_values_default, uint8_values_default, int16_values_default, uint16_values_default, int32_values_default, uint32_values_default, int64_values_default, uint64_values_default, string_values_default, alignment_check)
CDR_CODEC(rosbag_io::test_interface_files::MultiNested, array_of_arrays, array_of_bounded_sequences, array_of_unbounded_sequences, bounded_sequence_of_arrays, bounded_sequence_of_bounded_sequences, bounded_sequence_of_unbounded_sequences, unbounded_sequence_of_arrays, unbounded_sequence_of_bounded_sequences, unbounded_sequence_of_unbounded_sequences)
CDR_CODEC(rosbag_io::test_interface_files::Empty, structure_needs_at_least_one_member)
CDR_CODEC(rosbag_io::test_interface_files::Strings, string_value, string_value_default1, string_value_default2, string_value_default3, string_value_default4, string_value_default5, bounded_string_value, bounded_string_value_default1, bounded_string_value_default2, bounded_string_value_default3, bounded_string_value_default4, bounded_string_value_default5)
CDR_CODEC(rosbag_io::test_interface_files::Nested, basic_types_value)
CDR_CODEC(rosbag_io::test_interface_files::BoundedPlainSequences, bool_values, byte_values, char_values, float32_values, float64_values, int8_values, uint8_values, int16_values, uint16_values, int32_values, uint32_values, int64_values, uint64_values, basic_types_values, constants_values, defaults_values, bool_values_default, byte_values_default, char_values_default, float32_values_default, float64_values_default, int8_values_default, uint8_values_default, int16_values_default, uint16_values_default, int32_values_default, uint32_values_default, int64_values_default, uint64_values_default, alignment_check)
CDR_CODEC(rosbag_io::test_interface_files::WStrings, wstring_value, wstring_value_default1, wstring_value_default2, wstring_value_default3, array_of_wstrings, bounded_sequence_of_wstrings, unbounded_sequence_of_wstrings)

// std_msgs
CDR_CODEC(rosbag_io::std_msgs::MultiArrayDimension, label, size, stride)
CDR_CODEC(rosbag_io::std_msgs::MultiArrayLayout, dim, data_offset)
CDR_CODEC(rosbag_io::std_msgs::Int8MultiArray, layout, data)
CDR_CODEC(rosbag_io::std_msgs::Byte, data)
CDR_CODEC(rosbag_io::std_msgs::Int64MultiArray, layout, data)
CDR_CODEC(rosbag_io::std_msgs::Empty, structure_needs_at_least_one_member)
CDR_CODEC(rosbag_io::std_msgs::UInt8MultiArray, layout, data)
CDR_CODEC(rosbag_io::std_msgs::Float32MultiArray, layout, data)
CDR_CODEC(rosbag_io::std_msgs::Float32, data)
CDR_CODEC(rosbag_io::std_msgs::UInt32MultiArray, layout, data)
CDR_CODEC(rosbag_io::std_msgs::UInt16MultiArray, layout, data)
CDR_CODEC(rosbag_io::std_msgs::ByteMultiArray, layout, data)
CDR_CODEC(rosbag_io::std_msgs::Int8, data)
CDR_CODEC(rosbag_io::std_msgs::Int16MultiArray, layout, data)
CDR_CODEC(rosbag_io::std_msgs::UInt16, data)
CDR_CODEC(rosbag_io::std_msgs::Float64, data)
CDR_CODEC(rosbag_io::std_msgs::UInt64, data)
CDR_CODEC(rosbag_io::std_msgs::Float64MultiArray, layout, data)
CDR_CODEC(rosbag_io::std_msgs::Bool, data)
CDR_CODEC(rosbag_io::std_msgs::UInt32, data)
CDR_CODEC(rosbag_io::std_msgs::UInt8, data)
CDR_CODEC(rosbag_io::std_msgs::Int32MultiArray, layout, data)
CDR_CODEC(rosbag_io::std_msgs::UInt64MultiArray, layout, data)
CDR_CODEC(rosbag_io::std_msgs::Char, data)
CDR_CODEC(rosbag_io::std_msgs::Int64, data)
CDR_CODEC(rosbag_io::std_msgs::Header, stamp, frame_id)
CDR_CODEC(rosbag_io::std_msgs::String, data)
CDR_CODEC(rosbag_io::std_msgs::Int16, data)
CDR_CODEC(rosbag_io::std_msgs::ColorRGBA, r, g, b, a)
CDR_CODEC(rosbag_io::std_msgs::Int32, data)

// action_msgs
CDR_CODEC(rosbag_io::action_msgs::GoalInfo, goal_id, stamp)
CDR_CODEC(rosbag_io::action_msgs::GoalStatus, goal_info, status)
CDR_CODEC(rosbag_io::action_msgs::GoalStatusArray, status_list)

// diagnostic_msgs
CDR_CODEC(rosbag_io::diagnostic_msgs::KeyValue, key, value)
CDR_CODEC(rosbag_io::diagnostic_msgs::DiagnosticStatus, level, name, message, hardware_id, values)
CDR_CODEC(rosbag_io::diagnostic_msgs::DiagnosticArray, header, status)

// geometry_msgs
CDR_CODEC(rosbag_io::geometry_msgs::Quaternion, x, y, z, w)
CDR_CODEC(rosbag_io::geometry_msgs::Vector3, x, y, z)
CDR_CODEC(rosbag_io::geometry_msgs::Transform, translation, rotation)
CDR_CODEC(rosbag_io::geometry_msgs::Twist, linear, angular)
CDR_CODEC(rosbag_io::geometry_msgs::TwistStamped, header, twist)
CDR_CODEC(rosbag_io::geometry_msgs::Vector3Stamped, header, vector)
CDR_CODEC(rosbag_io::geometry_msgs::Accel, linear, angular)
CDR_CODEC(rosbag_io::geometry_msgs::AccelStamped, header, accel)
CDR_CODEC(rosbag_io::geometry_msgs::TransformStamped, header, child_frame_id, transform)
CDR_CODEC(rosbag_io::geometry_msgs::Point32, x, y, z)
CDR_CODEC(rosbag_io::geometry_msgs::Polygon, points)
CDR_CODEC(rosbag_io::geometry_msgs::PolygonInstance, polygon, id)
CDR_CODEC(rosbag_io::geometry_msgs::PolygonInstanceStamped, header, polygon)
CDR_CODEC(rosbag_io::geometry_msgs::Wrench, force, torque)
CDR_CODEC(rosbag_io::geometry_msgs::WrenchStamped, header, wrench)
CDR_CODEC(rosbag_io::geometry_msgs::AccelWithCovariance, accel, covariance)
CDR_CODEC(rosbag_io::geometry_msgs::AccelWithCovarianceStamped, header, accel)
CDR_CODEC(rosbag_io::geometry_msgs::Point, x, y, z)
CDR_CODEC(rosbag_io::geometry_msgs::Pose, position, orientation)
CDR_CODEC(rosbag_io::geometry_msgs::PoseStamped, header, pose)
CDR_CODEC(rosbag_io::geometry_msgs::PointStamped, header, point)
CDR_CODEC(rosbag_io::geometry_msgs::QuaternionStamped, header, quaternion)
CDR_CODEC(rosbag_io::geometry_msgs::PoseArray, header, poses)
CDR_CODEC(rosbag_io::geometry_msgs::TwistWithCovariance, twist, covariance)
CDR_CODEC(rosbag_io::geometry_msgs::TwistWithCovarianceStamped, header, twist)
CDR_CODEC(rosbag_io::geometry_msgs::Inertia, m, com, ixx, ixy, ixz, iyy, iyz, izz)
CDR_CODEC(rosbag_io::geometry_msgs::InertiaStamped, header, inertia)
CDR_CODEC(rosbag_io::geometry_msgs::VelocityStamped, header, body_frame_id, reference_frame_id, velocity)
CDR_CODEC(rosbag_io::geometry_msgs::PoseWithCovariance, pose, covariance)
CDR_CODEC(rosbag_io::geometry_msgs::PolygonStamped, header, polygon)
CDR_CODEC(rosbag_io::geometry_msgs::PoseWithCovarianceStamped, header, pose)

// lifecycle_msgs
CDR_CODEC(rosbag_io::lifecycle_msgs::Transition, id, label)
CDR_CODEC(rosbag_io::lifecycle_msgs::State, id, label)
CDR_CODEC(rosbag_io::lifecycle_msgs::TransitionEvent, stamp, transition, start_state, goal_state)
CDR_CODEC(rosbag_io::lifecycle_msgs::TransitionDescription, transition, start_state, goal_state)

// nav_msgs
CDR_CODEC(rosbag_io::nav_msgs::TrajectoryPoint, header, pose, velocity, acceleration, effort)
CDR_CODEC(rosbag_io::nav_msgs::Trajectory, header, points)
CDR_CODEC(rosbag_io::nav_msgs::GridCells, header, cell_width, cell_height, cells)
CDR_CODEC(rosbag_io::nav_msgs::MapMetaData, map_load_time, resolution, width, height, origin)
CDR_CODEC(rosbag_io::nav_msgs::OccupancyGrid, header, info, data)
CDR_CODEC(rosbag_io::nav_msgs::Odometry, header, child_frame_id, pose, twist)
CDR_CODEC(rosbag_io::nav_msgs::Path, header, poses)
CDR_CODEC(rosbag_io::nav_msgs::Goals, header, goals)

// rcl_interfaces
CDR_CODEC(rosbag_io::rcl_interfaces::LoggerLevel, name, level)
CDR_CODEC(rosbag_io::rcl_interfaces::FloatingPointRange, from_value, to_value, step)
CDR_CODEC(rosbag_io::rcl_interfaces::IntegerRange, from_value, to_value, step)
CDR_CODEC(rosbag_io::rcl_interfaces::ParameterDescriptor, name, type, description, additional_constraints, read_only, dynamic_typing, floating_point_range, integer_range)
CDR_CODEC(rosbag_io::rcl_interfaces::ParameterEventDescriptors, new_parameters, changed_parameters, deleted_parameters)
CDR_CODEC(rosbag_io::rcl_interfaces::SetLoggerLevelsResult, successful, reason)
CDR_CODEC(rosbag_io::rcl_interfaces::ParameterValue, type, bool_value, integer_value, double_value, string_value, byte_array_value, bool_array_value, integer_array_value, double_array_value, string_array_value)
CDR_CODEC(rosbag_io::rcl_interfaces::Parameter, name, value)
CDR_CODEC(rosbag_io::rcl_interfaces::ParameterEvent, stamp, node, new_parameters, changed_parameters, deleted_parameters)
CDR_CODEC(rosbag_io::rcl_interfaces::ListParametersResult, names, prefixes)
CDR_CODEC(rosbag_io::rcl_interfaces::SetParametersResult, successful, reason)
CDR_CODEC(rosbag_io::rcl_interfaces::ParameterType, structure_needs_at_least_one_member)
CDR_CODEC(rosbag_io::rcl_interfaces::Log, stamp, level, name, msg, file, function, line)

// rosgraph_msgs
CDR_CODEC(rosbag_io::rosgraph_msgs::Clock, clock)

// sensor_msgs
CDR_CODEC(rosbag_io::sensor_msgs::Range, header, radiation_type, field_of_view, min_range, max_range, range, variance)
CDR_CODEC(rosbag_io::sensor_msgs::LaserEcho, echoes)
CDR_CODEC(rosbag_io::sensor_msgs::RelativeHumidity, header, relative_humidity, variance)
CDR_CODEC(rosbag_io::sensor_msgs::ChannelFloat32, name, values)
CDR_CODEC(rosbag_io::sensor_msgs::PointCloud, header, points, channels)
CDR_CODEC(rosbag_io::sensor_msgs::MultiDOFJointState, header, joint_names, transforms, twist, wrench)
CDR_CODEC(rosbag_io::sensor_msgs::CompressedImage, header, format, data)
CDR_CODEC(rosbag_io::sensor_msgs::PointField, name, offset, datatype, count)
CDR_CODEC(rosbag_io::sensor_msgs::Joy, header, axes, buttons)
CDR_CODEC(rosbag_io::sensor_msgs::JoyFeedback, type, id, intensity)
CDR_CODEC(rosbag_io::sensor_msgs::JoyFeedbackArray, array)
CDR_CODEC(rosbag_io::sensor_msgs::FluidPressure, header, fluid_pressure, variance)
CDR_CODEC(rosbag_io::sensor_msgs::LaserScan, header, angle_min, angle_max, angle_increment, time_increment, scan_time, range_min, range_max, ranges, intensities)
CDR_CODEC(rosbag_io::sensor_msgs::RegionOfInterest, x_offset, y_offset, height, width, do_rectify)
CDR_CODEC(rosbag_io::sensor_msgs::Imu, header, orientation, orientation_covariance, angular_velocity, angular_velocity_covariance, linear_acceleration, linear_acceleration_covariance)
CDR_CODEC(rosbag_io::sensor_msgs::Illuminance, header, illuminance, variance)
CDR_CODEC(rosbag_io::sensor_msgs::MagneticField, header, magnetic_field, magnetic_field_covariance)
CDR_CODEC(rosbag_io::sensor_msgs::CameraInfo, header, height, width, distortion_model, d, k, r, p, binning_x, binning_y, roi)
CDR_CODEC(rosbag_io::sensor_msgs::MultiEchoLaserScan, header, angle_min, angle_max, angle_increment, time_increment, scan_time, range_min, range_max, ranges, intensities)
CDR_CODEC(rosbag_io::sensor_msgs::TimeReference, header, time_ref, source)
CDR_CODEC(rosbag_io::sensor_msgs::Image, header, height, width, encoding, is_bigendian, step, data)
CDR_CODEC(rosbag_io::sensor_msgs::NavSatStatus, status, service)
CDR_CODEC(rosbag_io::sensor_msgs::NavSatFix, header, status, latitude, longitude, altitude, position_covariance, position_covariance_type)
CDR_CODEC(rosbag_io::sensor_msgs::BatteryState, header, voltage, temperature, current, charge, capacity, design_capacity, percentage, power_supply_status, power_supply_health, power_supply_technology, present, cell_voltage, cell_temperature, location, serial_number)
CDR_CODEC(rosbag_io::sensor_msgs::Temperature, header, temperature, variance)
CDR_CODEC(rosbag_io::sensor_msgs::PointCloud2, header, height, width, fields, is_bigendian, point_step, row_step, data, is_dense)
CDR_CODEC(rosbag_io::sensor_msgs::JointState, header, name, position, velocity, effort)

// service_msgs
CDR_CODEC(rosbag_io::service_msgs::ServiceEventInfo, event_type, stamp, client_gid, sequence_number)

// shape_msgs
CDR_CODEC(rosbag_io::shape_msgs::SolidPrimitive, type, dimensions, polygon)
CDR_CODEC(rosbag_io::shape_msgs::Plane, coef)
CDR_CODEC(rosbag_io::shape_msgs::MeshTriangle, vertex_indices)
CDR_CODEC(rosbag_io::shape_msgs::Mesh, triangles, vertices)

// statistics_msgs
CDR_CODEC(rosbag_io::statistics_msgs::StatisticDataType, structure_needs_at_least_one_member)
CDR_CODEC(rosbag_io::statistics_msgs::StatisticDataPoint, data_type, data)
CDR_CODEC(rosbag_io::statistics_msgs::MetricsMessage, measurement_source_name, metrics_source, unit, window_start, window_stop, statistics)

// stereo_msgs
CDR_CODEC(rosbag_io::stereo_msgs::DisparityImage, header, image, f, t, valid_window, min_disparity, max_disparity, delta_d)

// test_msgs
CDR_CODEC(rosbag_io::test_msgs::Builtins, duration_value, time_value)

// tf2_msgs
CDR_CODEC(rosbag_io::tf2_msgs::TFMessage, transforms)
CDR_CODEC(rosbag_io::tf2_msgs::TF2Error, error, error_string)

// trajectory_msgs
CDR_CODEC(rosbag_io::trajectory_msgs::MultiDOFJointTrajectoryPoint, transforms, velocities, accelerations, time_from_start)
CDR_CODEC(rosbag_io::trajectory_msgs::JointTrajectoryPoint, positions, velocities, accelerations, effort, time_from_start)
CDR_CODEC(rosbag_io::trajectory_msgs::JointTrajectory, header, joint_names, points)
CDR_CODEC(rosbag_io::trajectory_msgs::MultiDOFJointTrajectory, header, joint_names, points)

// type_description_interfaces
CDR_CODEC(rosbag_io::type_description_interfaces::FieldType, type_id, capacity, string_capacity, nested_type_name)
CDR_CODEC(rosbag_io::type_description_interfaces::Field, name, type, default_value)
CDR_CODEC(rosbag_io::type_description_interfaces::IndividualTypeDescription, type_name, fields)
CDR_CODEC(rosbag_io::type_description_interfaces::TypeSource, type_name, encoding, raw_file_contents)
CDR_CODEC(rosbag_io::type_description_interfaces::KeyValue, key, value)
CDR_CODEC(rosbag_io::type_description_interfaces::TypeDescription, type_description, referenced_type_descriptions)

// visualization_msgs
CDR_CODEC(rosbag_io::visualization_msgs::MenuEntry, id, parent_id, title, command, command_type)
CDR_CODEC(rosbag_io::visualization_msgs::UVCoordinate, u, v)
CDR_CODEC(rosbag_io::visualization_msgs::MeshFile, filename, data)
CDR_CODEC(rosbag_io::visualization_msgs::Marker, header, ns, id, type, action, pose, scale, color, lifetime, frame_locked, points, colors, texture_resource, texture, uv_coordinates, text, mesh_resource, mesh_file, mesh_use_embedded_materials)
CDR_CODEC(rosbag_io::visualization_msgs::InteractiveMarkerControl, name, orientation, orientation_mode, interaction_mode, always_visible, markers, independent_marker_orientation, description)
CDR_CODEC(rosbag_io::visualization_msgs::InteractiveMarker, header, pose, name, description, scale, menu_entries, controls)
CDR_CODEC(rosbag_io::visualization_msgs::InteractiveMarkerPose, header, pose, name)
CDR_CODEC(rosbag_io::visualization_msgs::InteractiveMarkerUpdate, server_id, seq_num, type, markers, poses, erases)
CDR_CODEC(rosbag_io::visualization_msgs::ImageMarker, header, ns, id, type, action, position, scale, outline_color, filled, fill_color, lifetime, points, outline_colors)
CDR_CODEC(rosbag_io::visualization_msgs::InteractiveMarkerFeedback, header, client_id, marker_name, control_name, event_type, pose, menu_entry_id, mouse_point, mouse_point_valid)
CDR_CODEC(rosbag_io::visualization_msgs::MarkerArray, markers)
CDR_CODEC(rosbag_io::visualization_msgs::InteractiveMarkerInit, server_id, seq_num, markers)

template<typename T>
constexpr const char *get_type_description_hash();

template<>
constexpr const char *get_type_description_hash<rosbag_io::type_description_interfaces::IndividualTypeDescription>() {
    return "RIHS01_55c827d86c3c141bdd318fe6c22e11190e4d3b37c8f4f9751a084aa05ce96560";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::type_description_interfaces::TypeSource>() {
    return "RIHS01_faeaec7596c04ecf5b6e99ad225e4c7cbb997ad5435f793526fb3984d011aae5";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::type_description_interfaces::FieldType>() {
    return "RIHS01_a70b6dd919645a03a3586f7f821defbc886ea3e531a1d95cc0f380a3973ccaa6";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::type_description_interfaces::Field>() {
    return "RIHS01_c0b01379cd4226281285ccaf6be46653968f855f7c5e41614ff5d7a854efef7c";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::type_description_interfaces::KeyValue>() {
    return "RIHS01_274fe56bf14f33c7512e34c646a37579ee36779f745f049a9760763e817f0c42";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::type_description_interfaces::TypeDescription>() {
    return "RIHS01_739f2508c9fa3a6f330913ff5b9d25fb74159a077da71e1087f51a60c12a080b";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rosgraph_msgs::Clock>() {
    return "RIHS01_692f7a66e93a3c83e71765d033b60349ba68023a8c689a79e48078bcb5c58564";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_msgs::Builtins>() {
    return "RIHS01_9e61888e7521dda35c21ac6b6cabbcaff8dae88b6d67b25b9078fdb9abf56303";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::statistics_msgs::StatisticDataType>() {
    return "RIHS01_840d83bd5dc660e0c6e996f9e1ab80bec3c5a91976360a40d6cc579a37a8c959";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::statistics_msgs::StatisticDataPoint>() {
    return "RIHS01_b7e61a407346ea912effb6954023d2d2c9adf8f7bc10f6cae576d350c445f6a5";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::statistics_msgs::MetricsMessage>() {
    return "RIHS01_36a67fb499fc2a11b8b9ff9ac735ed76e8d5a1f7775d6d5b97b625188ec68e20";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::builtin_interfaces::Time>() {
    return "RIHS01_b106235e25a4c5ed35098aa0a61a3ee9c9b18d197f398b0e4206cea9acf9c197";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::builtin_interfaces::Duration>() {
    return "RIHS01_e8d009f659816f758b75334ee1a9ca5b5c0b859843261f14c7f937349599d93b";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::lifecycle_msgs::TransitionEvent>() {
    return "RIHS01_78b19e2be41a797fc009c96bda68944182edabec7852cccd928a40bc06f6f9d7";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::lifecycle_msgs::Transition>() {
    return "RIHS01_c65d7b31ea134cba4f54fc867b817979be799f7452035cd35fac9b7421fb3424";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::lifecycle_msgs::State>() {
    return "RIHS01_dd2d02b82f3ebc858e53c431b1e6e91f3ffc71436fc81d0715214ac6ee2107a0";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::lifecycle_msgs::TransitionDescription>() {
    return "RIHS01_c5f1cd4bb1ad2ba0e3329d4ac7015c52a674a72c1faf7974c37a33f4f6048b28";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::service_msgs::ServiceEventInfo>() {
    return "RIHS01_41bcbbe07a75c9b52bc96bfd5c24d7f0fc0a08c0cb7921b3373c5732345a6f45";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::action_msgs::GoalStatusArray>() {
    return "RIHS01_6c1684b00f177d37438febe6e709fc4e2b0d4248dca4854946f9ed8b30cda83e";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::action_msgs::GoalInfo>() {
    return "RIHS01_6398fe763154554353930716b225947f93b672f0fb2e49fdd01bb7a7e37933e9";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::action_msgs::GoalStatus>() {
    return "RIHS01_32f4cfd717735d17657e1178f24431c1ce996c878c515230f6c5b3476819dbb9";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::LoggerLevel>() {
    return "RIHS01_95785cc42f048ab4f395af65035aeaf2181d8e1c7a44edb8ad4558445fdb43c0";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::FloatingPointRange>() {
    return "RIHS01_e6af23a23c177fee5f3075c8b1e435162a9b63c863d78c06017460b49684262d";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::ParameterEventDescriptors>() {
    return "RIHS01_456f90915d72ef69379e702ef3ba2a115098ff677eab9c0080fa11239c6b147e";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::SetLoggerLevelsResult>() {
    return "RIHS01_9316e5e679a5b72d2dd7fd80c539bae9e106fa0890a06dc5da3a8177a3ff6909";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::ParameterEvent>() {
    return "RIHS01_043e627780fcad87a22d225bc2a037361dba713fca6a6b9f4b869a5aa0393204";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::ListParametersResult>() {
    return "RIHS01_237ae3428413dcbcfb452b510c42355f3a2b021dc091afa3e18526d57022f1cd";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::Parameter>() {
    return "RIHS01_ddfe6442cffc462317adb5c92536a7b6dd55858c5c3e1e328165a6b73c2831af";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::SetParametersResult>() {
    return "RIHS01_cfcc0fb0371ee5159b403960ef4300f8f9d2f1fd6117c8666b7f9654d528a9b1";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::ParameterType>() {
    return "RIHS01_df29ed057a834862187be24dd187d981790ff3ea6502f4cd27b432cbc42c6d46";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::ParameterDescriptor>() {
    return "RIHS01_52175dbfda6c51153101d33d2a9da05743f66f02d5ab2ca9ec4709b46b73d704";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::Log>() {
    return "RIHS01_e28ce254ca8abc06abf92773b74602cdbf116ed34fbaf294fb9f81da9f318eac";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::IntegerRange>() {
    return "RIHS01_f7b7fdc0f65f07702e099218e13288c3963bcb9345bde78b560e6cd19800fc5a";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::rcl_interfaces::ParameterValue>() {
    return "RIHS01_115fc089a387e23c7ecd3525c9189c379109119d6ab82e8dfbde0fdf6a7f9b68";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::nav_msgs::Trajectory>() {
    return "RIHS01_d3913ce7dde2bcfce38a35aa69952c5e5e9abd274a4f85d5c46f16d875c04d83";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::nav_msgs::GridCells>() {
    return "RIHS01_bb99c2f5d0a04750745a81ec6a8147aa373cce5bd17c8cd6507f2413354a6933";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::nav_msgs::TrajectoryPoint>() {
    return "RIHS01_f0861d4358bd21bf3fc1372a490ad3ae9cac4df45461f9f772cea2a9ad71587c";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::nav_msgs::OccupancyGrid>() {
    return "RIHS01_8d348150c12913a31ee0ec170fbf25089e4745d17035792a1ba94d6f0bc0cfc7";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::nav_msgs::MapMetaData>() {
    return "RIHS01_2772d4b2000ef2b35dbaeb80fd3946c1369f817fb4f75677d916d27c17d763c8";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::nav_msgs::Odometry>() {
    return "RIHS01_3cc97dc7fb7502f8714462c526d369e35b603cfc34d946e3f2eda2766dfec6e0";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::nav_msgs::Path>() {
    return "RIHS01_1957a5bb3cee5da65c4e52e52b65a93df227efce4c20f8458b36e73066ca334b";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::nav_msgs::Goals>() {
    return "RIHS01_02305a51633b5c04d8979b878a7577cafd422f8a07465c878b17a920af3759e9";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::Quaternion>() {
    return "RIHS01_8a765f66778c8ff7c8ab94afcc590a2ed5325a1d9a076ffff38fbce36f458684";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::Vector3>() {
    return "RIHS01_cc12fe83e4c02719f1ce8070bfd14aecd40f75a96696a67a2a1f37f7dbb0765d";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::Transform>() {
    return "RIHS01_beb83fbe698636351461f6f35d1abb20010c43d55374d81bd041f1ba2581fddc";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::TwistStamped>() {
    return "RIHS01_5f0fcd4f81d5d06ad9b4c4c63e3ea51b82d6ae4d0558f1d475229b1121db6f64";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::Vector3Stamped>() {
    return "RIHS01_d4829622288cbb443886e7ea94ea5671a3b1be6bab4ad04224432a65f7d7887a";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::AccelStamped>() {
    return "RIHS01_ef1df9eabae0a708cc049a061ebcddc4e2a5f745730100ba680e086a9698b165";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::TransformStamped>() {
    return "RIHS01_0a241f87d04668d94099cbb5ba11691d5ad32c2f29682e4eb5653424bd275206";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::PolygonInstanceStamped>() {
    return "RIHS01_802f37ea4398d7ce547936aab1fd278923716a13c63373887cd896957434ce2f";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::WrenchStamped>() {
    return "RIHS01_8dc3deaf06b2ab281f9f9a742a8961c328ca7cec16e3fd6586d3a5c83fa78f77";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::AccelWithCovarianceStamped>() {
    return "RIHS01_61c9ad8928e71dd95ce791b2f02809ee2a0bbcc42cd0e4047fd00a822a08e444";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::PoseStamped>() {
    return "RIHS01_10f3786d7d40fd2b54367835614bff85d4ad3b5dab62bf8bca0cc232d73b4cd8";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::Polygon>() {
    return "RIHS01_3782f9f0bf044964d692d6c017d705e37611afb1f0bf6a9dee248a7dda0f784a";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::Point32>() {
    return "RIHS01_2fc4db7cae16a4582c79a56b66173a8d48d52c7dc520ddc55a0d4bcf2a4bfdbc";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::PointStamped>() {
    return "RIHS01_4c0296af86e01e562e9e0405d138a01537247580076c58ea38d7923ac1045897";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::Wrench>() {
    return "RIHS01_018e8519d57c16adbe97c9fe1460ef21fec7e31bc541de3d653a35895677ce52";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::QuaternionStamped>() {
    return "RIHS01_381add86c6c3160644d228ca342182c7fd6c7fab11c7a85ad817a9cc22dbac6e";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::PoseArray>() {
    return "RIHS01_af0cc36d190e104d546d168d6b39df04fa4b4ccecf59cb4c9ed328d3d5004aa0";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::TwistWithCovarianceStamped>() {
    return "RIHS01_77b67434531e6529b7a0091357b186b6ebdb17fd9ffd3e0c7ce9d3fb11a44563";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::InertiaStamped>() {
    return "RIHS01_766be45976252babf7f9d8ac4ae7c912a7ceccf71035622529f27518b695aa09";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::Twist>() {
    return "RIHS01_9c45bf16fe0983d80e3cfe750d6835843d265a9a6c46bd2e609fcddde6fb8d2a";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::VelocityStamped>() {
    return "RIHS01_55e7196186c8dbe4375278d7f1ac050dd8c9bacade1cf3eef8460fa667bd2457";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::TwistWithCovariance>() {
    return "RIHS01_49f574f033f095d8b6cd1beaca5ca7925e296e84af1716d16c89d38b059c8c18";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::PoseWithCovariance>() {
    return "RIHS01_9a7c0fd234b7f45c6098745ecccd773ca1085670e64107135397aee31c02e1bb";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::Inertia>() {
    return "RIHS01_2ddd5dab5c347825ba2e56c895ddccfd0b8efe53ae931bf67f905529930b4bd7";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::Point>() {
    return "RIHS01_6963084842a9b04494d6b2941d11444708d892da2f4b09843b9c43f42a7f6881";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::PolygonStamped>() {
    return "RIHS01_b7cf07932f1523d4b4088075945c1a0141f7cd21da87cc940fc61652e9138b46";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::Accel>() {
    return "RIHS01_dc448243ded9b1fcbcca24aba0c22f013dae06c354ba2d849571c0a2a3f57ca0";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::Pose>() {
    return "RIHS01_d501954e9476cea2996984e812054b68026ae0bfae789d9a10b23daf35cc90fa";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::PoseWithCovarianceStamped>() {
    return "RIHS01_26432f9803e43727d3c8f668d1fdb3c630f548af631e2f4e31382371bfea3b6e";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::PolygonInstance>() {
    return "RIHS01_fa1cb3dc774329865258afef74f65b0553d487510c6d0f93ba38cc32d62ac0e5";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::geometry_msgs::AccelWithCovariance>() {
    return "RIHS01_230d51bd53bc36f260574e73b42941cefe44684753480b6fc330c032c5db5997";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::trajectory_msgs::MultiDOFJointTrajectoryPoint>() {
    return "RIHS01_6ada1085b5ee64eaa069b074968e69f0e27c8c5e6f5bb0586dd1c834ef0e32b8";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::trajectory_msgs::JointTrajectory>() {
    return "RIHS01_179b33eba59d676f6d967ac71fe35e7ca2f64b2f3928f4a018cec115e213796e";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::trajectory_msgs::MultiDOFJointTrajectory>() {
    return "RIHS01_3a18fd095292a65cfde8833c72985a30af981f3ec44494655c6267262b443a4a";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::trajectory_msgs::JointTrajectoryPoint>() {
    return "RIHS01_de8907036d8bd45aac6f30cc9044a3d4a329c42cbf719aff7d95a584cfa532d7";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::stereo_msgs::DisparityImage>() {
    return "RIHS01_1ec1ff6b5bace919e4544a37f2d96ead9f81783701b7b7a4d97a09325ecf2711";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::diagnostic_msgs::DiagnosticArray>() {
    return "RIHS01_5a8a36efb05fb25070fa0fb3810290c0e6cd4862b54a8fb975a1ee8dc55a333e";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::diagnostic_msgs::DiagnosticStatus>() {
    return "RIHS01_b0e3e692ea2d54a8af2f4ef1930e81556a2db55216b771f8a7d2724ed47bf0e4";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::diagnostic_msgs::KeyValue>() {
    return "RIHS01_d68081eaa540288c5440753baecef0c4e16e81a5f78ad68902ded5100413bb42";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::Range>() {
    return "RIHS01_b42b62562e93cbfe9d42b82fe5994dfa3d63d7d5c90a317981703f7388adff3a";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::LaserEcho>() {
    return "RIHS01_0fbc05a0db7d37fe52c0f0375356db55da0046f7ef5bd27ca6b34bd0582bc952";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::RelativeHumidity>() {
    return "RIHS01_8687c99b4fb393cb2e545e407b5ea7fd0b5d8960bcd849a0f86c544740138839";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::PointCloud>() {
    return "RIHS01_614593df71d3c2b9bd4604a71b750fd218f0d65c045ea988b713719455a65b3b";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::MultiDOFJointState>() {
    return "RIHS01_4d4ded702cfba7ff3ec783835c1a1425f75e53939a430ff355d1fee4b3bbc40b";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::CompressedImage>() {
    return "RIHS01_15640771531571185e2efc8a100baf923961a4d15d5569652e6cb6691e8e371a";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::PointField>() {
    return "RIHS01_5c6a4750728c2bcfbbf7037225b20b02d4429634732146b742dee1726637ef01";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::Joy>() {
    return "RIHS01_0d356c79cad3401e35ffeb75a96a96e08be3ef896b8b83841d73e890989372c5";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::JoyFeedbackArray>() {
    return "RIHS01_3287c32e1b688cae04555e465443df3cca7dae76ee4ebf85c4658d585037bcaa";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::FluidPressure>() {
    return "RIHS01_22dfb2b145a0bd5a31a1ac3882a1b32148b51d9b2f3bab250290d66f3595bc32";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::LaserScan>() {
    return "RIHS01_64c191398013af96509d518dac71d5164f9382553fce5c1f8cca5be7924bd828";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::JoyFeedback>() {
    return "RIHS01_231dd362f71d6fc08272770d07120ad5fe5874ce2dbac70109b28986834290cd";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::RegionOfInterest>() {
    return "RIHS01_ad16bcba5f9131dcdba6fbded19f726f5440e3c513b4fb586dd3027eeed8abb1";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::Imu>() {
    return "RIHS01_7d9a00ff131080897a5ec7e26e315954b8eae3353c3f995c55faf71574000b5b";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::Illuminance>() {
    return "RIHS01_b954b25f452fcf81a91c9c2a7e3b3fd85c4c873d452aecb3cfd8fd1da732a22d";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::MagneticField>() {
    return "RIHS01_e80f32f56a20486c9923008fc1a1db07bbb273cbbf6a5b3bfa00835ee00e4dff";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::CameraInfo>() {
    return "RIHS01_b3dfd68ff46c9d56c80fd3bd4ed22c7a4ddce8c8348f2f59c299e73118e7e275";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::MultiEchoLaserScan>() {
    return "RIHS01_ba5eac341cd5bbb2701527aa4568e8baec172b69cadb9a1945d6f149d087ee48";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::TimeReference>() {
    return "RIHS01_dd66e84cf40bbb5d5a40472e6ecf2675a031334d4c426abdb2ad41801a8efc99";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::Image>() {
    return "RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::NavSatFix>() {
    return "RIHS01_62223ab3fe210a15976021da7afddc9e200dc9ec75231c1b6a557fc598a65404";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::NavSatStatus>() {
    return "RIHS01_d1ed3befa628e09571bd273b888ba1c1fd187c9a5e0006b385d7e5e9095a3204";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::BatteryState>() {
    return "RIHS01_4bee5dfce981c98faa6828b868307a0a73f992ed0789f374ee96c8f840e69741";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::Temperature>() {
    return "RIHS01_72514a14126ab9f8a9abec974c78e5610a367b59db5da355ff1fb982d5bad4b8";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::PointCloud2>() {
    return "RIHS01_9198cabf7da3796ae6fe19c4cb3bdd3525492988c70522628af5daa124bae2b5";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::JointState>() {
    return "RIHS01_a13ee3a330e346c9d87b5aa18d24e11690752bd33a0350f11c5882bc9179260e";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::sensor_msgs::ChannelFloat32>() {
    return "RIHS01_92665437ddf39346f4ba39ee32e648390605b633cc077d40f4bd4d7b58af6cd4";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Int8MultiArray>() {
    return "RIHS01_f21998d4b492abd63330765d75d5831238d400740386f651f13a872a4d2188db";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Byte>() {
    return "RIHS01_41e1a3345f73fe93ede006da826a6ee274af23dd4653976ff249b0f44e3e798f";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Int64MultiArray>() {
    return "RIHS01_e60f9fe34d697f0939ad49d33158693c1277fbac0e2f04b7c2995dc21c89b422";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Empty>() {
    return "RIHS01_20b625256f32d5dbc0d04fee44f43c41e51c70d3502f84b4a08e7a9c26a96312";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::MultiArrayLayout>() {
    return "RIHS01_4c66e6f78e740ac103a94cf63259f968e48c617e7699e829b63c21a5cb50dac6";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::UInt8MultiArray>() {
    return "RIHS01_5687e861b8d307a5e48b7515467ae7a5fc2daf805bd0ce6d8e9e604bade9f385";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Float32MultiArray>() {
    return "RIHS01_0599f6f85b4bfca379873a0b4375a0aca022156bd2d7021275d116ed1fa8bfe0";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Float32>() {
    return "RIHS01_7170d3d8f841f7be3172ce5f4f59f3a4d7f63b0447e8b33327601ad64d83d6e2";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::UInt32MultiArray>() {
    return "RIHS01_6c2577c7ad3cbdcc2164a41c12f1d5ad314ea320f3fb1ee47e78019fe16bb5b0";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::UInt16MultiArray>() {
    return "RIHS01_94fe73428ec63baecc774f8fb82406123e9291cf728f1b7c91caf5335129492b";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::ByteMultiArray>() {
    return "RIHS01_972fec7f50ab3c1d06783c228e79e8a9a509021708c511c059926261ada901d4";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Int8>() {
    return "RIHS01_26525065a403d972cb672f0777e333f0c799ad444ae5fcd79e43d1e73bd0f440";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Int16MultiArray>() {
    return "RIHS01_b58810e8e5b90fb19a5062469eb8409f5ab11a446d60de7157a1457e52a076ce";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::UInt16>() {
    return "RIHS01_08a406e4b022bc22e907f985d6a9e9dd1d4fbecae573549cf49350113e7757b1";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Float64>() {
    return "RIHS01_705ba9c3d1a09df43737eb67095534de36fd426c0587779bda2bc51fe790182a";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::UInt64>() {
    return "RIHS01_fbdc52018fc13755dce18024d1a671c856aa8b4aaf63adfb095b608f98e8c943";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Float64MultiArray>() {
    return "RIHS01_1025ddc6b9552d191f89ef1a8d2f60f3d373e28b283d8891ddcc974e8c55397f";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Bool>() {
    return "RIHS01_feb91e995ff9ebd09c0cb3d2aed18b11077585839fb5db80193b62d74528f6c9";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::UInt32>() {
    return "RIHS01_a5c874829b752bc5fa190024b0ad76f578cc278271e855c7d02a818b3516fb4a";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::UInt8>() {
    return "RIHS01_6138bd83d8c3569cb80a667db03cfc1629f529fee79d944c39c34e352e72f010";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::MultiArrayDimension>() {
    return "RIHS01_5e773a60a4c7fc8a54985f307c7837aa2994252a126c301957a24e31282c9cbe";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Int32MultiArray>() {
    return "RIHS01_84a7346323525d1b4dfca899df3820f245e54009dac5a6b69217d14fdefd1701";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::UInt64MultiArray>() {
    return "RIHS01_fc1c685c2f76bdc6983da025cb25d2db5fb5157b059e300f6d957d86f981b366";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Char>() {
    return "RIHS01_3ad2d04dd29ba19d04b16659afa3ccaedd691914b02a64e82e252f2fa6a586a9";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Int64>() {
    return "RIHS01_8cd1048c2f186b6bd9a92472dc1ce51723c0833a221e2b7aecfff111774f4b49";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Header>() {
    return "RIHS01_f49fb3ae2cf070f793645ff749683ac6b06203e41c891e17701b1cb597ce6a01";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::String>() {
    return "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Int16>() {
    return "RIHS01_1dcc3464e47c288a55f943a389d337cdb06804de3f5cd7a266b0de718eee17e5";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::ColorRGBA>() {
    return "RIHS01_77a7a5b9ae477306097665106e0413ba74440245b1f3d0c6d6405fe5c7813fe8";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::std_msgs::Int32>() {
    return "RIHS01_b6578ded3c58c626cfe8d1a6fb6e04f706f97e9f03d2727c9ff4e74b1cef0deb";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::visualization_msgs::MenuEntry>() {
    return "RIHS01_22170c387c70fd4236232ec902de8604e72ff027342c7c0f28ad9f68c64c51d6";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::visualization_msgs::InteractiveMarkerUpdate>() {
    return "RIHS01_0a8b000c4fd4d50876ac716a7de018911599a2f015795388e956a2ca8b0c54f0";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::visualization_msgs::UVCoordinate>() {
    return "RIHS01_f27f7ed21fe360c6066944f856b801a0c0d1e94e815b6886444b42d90b196a26";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::visualization_msgs::InteractiveMarkerControl>() {
    return "RIHS01_60e2fa36344f5f4791b24a809542a18bffd555f563550d4b22b3bbfc31ec0ed5";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::visualization_msgs::ImageMarker>() {
    return "RIHS01_603152491ef2331c200a5305230d31f6e8704875944b388da0f547c415d11836";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::visualization_msgs::InteractiveMarkerPose>() {
    return "RIHS01_c60e9a4407d5f709a63e0fe9caea324aee08fe717cd090209ebe35012ce7cb66";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::visualization_msgs::InteractiveMarkerFeedback>() {
    return "RIHS01_6cc48741df9f05d19ba7d9ea3101e9fcd1309c9d6bda3c55668ba607492f725e";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::visualization_msgs::MeshFile>() {
    return "RIHS01_7710ece15a148fb7c9b546364cfb215bb06098087bd6394fe5b73a493508f8c4";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::visualization_msgs::MarkerArray>() {
    return "RIHS01_86cb8800b6fb05b5eff1abd7a56f62a5641d3ae9a1c29e78e67e704f1d067dcf";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::visualization_msgs::Marker>() {
    return "RIHS01_45b13ccf791f225962bf74e746f9644518855d783a6f42ba0cc14fde2b4f3ce0";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::visualization_msgs::InteractiveMarkerInit>() {
    return "RIHS01_23fda1b3373b154d9d6408dd7b9f8129b2a2b76b905ee421e8c4109d8bf71f78";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::visualization_msgs::InteractiveMarker>() {
    return "RIHS01_3d5b51448b51d73b0f395b94d259edd3a5d269ae9f7d9fd5cceb9ae4b72be346";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::shape_msgs::SolidPrimitive>() {
    return "RIHS01_2802a15190aadc3f496584df4b0b4c5824d8a0b31aaef839faa75bc34dda38ac";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::shape_msgs::Plane>() {
    return "RIHS01_dfbfe8314689c850615d4a727af017e9aa86c10e369a606c8c851ef8f16c58c8";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::shape_msgs::MeshTriangle>() {
    return "RIHS01_618e5c073eeb729e433ef6226e72c01d995c459fb7d76348c9700409a5020bd0";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::shape_msgs::Mesh>() {
    return "RIHS01_f2150b82d8ee7e8bc3f396a2b158aefb4b9a5510a474be271ba1268aebb55289";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::unique_identifier_msgs::UUID>() {
    return "RIHS01_1b8e8aca958cbea28fe6ef60bf6c19b683c97a9ef60bb34752067d0f2f7ab437";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_interface_files::BoundedSequences>() {
    return "RIHS01_a9c6ddf375f5ffd4f37f3dbe73082652c7ca150b52bd4e03a73d016fc3e72ff7";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_interface_files::MultiNested>() {
    return "RIHS01_bd6788a45ab1138ffa579baf35270d51d396a3595370ab8c7a079958bb933bbb";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_interface_files::Constants>() {
    return "RIHS01_b72f1a454ff7936bbaabe3a92f8fdff0bf15287f7d2862aef9f705ff018c9ab4";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_interface_files::Empty>() {
    return "RIHS01_9dcf6bec5f8eb5056b8a0a6b3aab22f43d31b5ee3b6d8c9842005d32816001f9";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_interface_files::Strings>() {
    return "RIHS01_17c1954b0c0f607e04df045fda8c7d86981c922bb17738e6b55442ae0f54f61d";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_interface_files::UnboundedSequences>() {
    return "RIHS01_c4c1310b554263d0e2c3ec3d4f3f86bd5a91b773fd7faba57a3e58b70da180f5";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_interface_files::Arrays>() {
    return "RIHS01_f2a373b74b93feccf53bd195bfd5d6d33f3b8770c44fbe07e5bdb80bcba91b0a";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_interface_files::Nested>() {
    return "RIHS01_f7508dd21e8e3a45218396836e71303befa72c54067dc6ceb50f499e636379ae";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_interface_files::BoundedPlainSequences>() {
    return "RIHS01_577a9b4de61219f4699274702985dfd35f4ada2bc88cf57251a174339c35f9fa";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_interface_files::BasicTypes>() {
    return "RIHS01_8614a017261eb9eecc4cf82f044feab34bedbd2b83c031f451ba15e8daa97247";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_interface_files::WStrings>() {
    return "RIHS01_0000a1a8993688910ee933bebe3bb681c0b4c35d70053d44b5d3fbc144e68270";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::test_interface_files::Defaults>() {
    return "RIHS01_577d96cd5175213ee96074a8fd9bf4b83e00fd2e1db6e5e75ae688cd27029212";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::tf2_msgs::TFMessage>() {
    return "RIHS01_e369d0f05a23ae52508854b66f6aa0437f3449d652e8cbf22d5abe85d020f087";
}

template<>
constexpr const char *get_type_description_hash<rosbag_io::tf2_msgs::TF2Error>() {
    return "RIHS01_db2485e7d6a0ec75bf087e058ee45df682acc3a621ca7780503d10aac141809a";
}
