/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/message/ros1_messages.hpp"
#include "rosbag_io/serialization/ros1_serialization.hpp"

// ros
ROS_CODEC(rosbag_io::ros::Time, sec, nsec)
ROS_CODEC(rosbag_io::ros::Duration, sec, nsec)
ROS_CODEC(rosbag_io::ros::Header, seq, stamp, frame_id)

// std_msgs
ROS_CODEC(rosbag_io::std_msgs::MultiArrayDimension, label, size, stride)
ROS_CODEC(rosbag_io::std_msgs::MultiArrayLayout, dim, data_offset)
ROS_CODEC(rosbag_io::std_msgs::Int8MultiArray, layout, data)
ROS_CODEC(rosbag_io::std_msgs::Byte, data)
ROS_CODEC(rosbag_io::std_msgs::Int64MultiArray, layout, data)
ROS_CODEC(rosbag_io::std_msgs::Empty, structure_needs_at_least_one_member)
ROS_CODEC(rosbag_io::std_msgs::UInt8MultiArray, layout, data)
ROS_CODEC(rosbag_io::std_msgs::Float32MultiArray, layout, data)
ROS_CODEC(rosbag_io::std_msgs::Float32, data)
ROS_CODEC(rosbag_io::std_msgs::UInt32MultiArray, layout, data)
ROS_CODEC(rosbag_io::std_msgs::UInt16MultiArray, layout, data)
ROS_CODEC(rosbag_io::std_msgs::ByteMultiArray, layout, data)
ROS_CODEC(rosbag_io::std_msgs::Int8, data)
ROS_CODEC(rosbag_io::std_msgs::Int16MultiArray, layout, data)
ROS_CODEC(rosbag_io::std_msgs::UInt16, data)
ROS_CODEC(rosbag_io::std_msgs::Float64, data)
ROS_CODEC(rosbag_io::std_msgs::UInt64, data)
ROS_CODEC(rosbag_io::std_msgs::Float64MultiArray, layout, data)
ROS_CODEC(rosbag_io::std_msgs::Bool, data)
ROS_CODEC(rosbag_io::std_msgs::UInt32, data)
ROS_CODEC(rosbag_io::std_msgs::UInt8, data)
ROS_CODEC(rosbag_io::std_msgs::Int32MultiArray, layout, data)
ROS_CODEC(rosbag_io::std_msgs::UInt64MultiArray, layout, data)
ROS_CODEC(rosbag_io::std_msgs::Char, data)
ROS_CODEC(rosbag_io::std_msgs::Int64, data)
ROS_CODEC(rosbag_io::std_msgs::Header, seq, stamp, frame_id)
ROS_CODEC(rosbag_io::std_msgs::Time, data)
ROS_CODEC(rosbag_io::std_msgs::Duration, data)
ROS_CODEC(rosbag_io::std_msgs::String, data)
ROS_CODEC(rosbag_io::std_msgs::Int16, data)
ROS_CODEC(rosbag_io::std_msgs::ColorRGBA, r, g, b, a)
ROS_CODEC(rosbag_io::std_msgs::Int32, data)

// actionlib_msgs
ROS_CODEC(rosbag_io::actionlib_msgs::GoalID, stamp, id)
ROS_CODEC(rosbag_io::actionlib_msgs::GoalStatus, goal_id, status, text)
ROS_CODEC(rosbag_io::actionlib_msgs::GoalStatusArray, header, status_list)

// diagnostic_msgs
ROS_CODEC(rosbag_io::diagnostic_msgs::KeyValue, key, value)
ROS_CODEC(rosbag_io::diagnostic_msgs::DiagnosticStatus, level, name, message, hardware_id, values)
ROS_CODEC(rosbag_io::diagnostic_msgs::DiagnosticArray, header, status)

// geometry_msgs
ROS_CODEC(rosbag_io::geometry_msgs::Quaternion, x, y, z, w)
ROS_CODEC(rosbag_io::geometry_msgs::Vector3, x, y, z)
ROS_CODEC(rosbag_io::geometry_msgs::Transform, translation, rotation)
ROS_CODEC(rosbag_io::geometry_msgs::Twist, linear, angular)
ROS_CODEC(rosbag_io::geometry_msgs::TwistStamped, header, twist)
ROS_CODEC(rosbag_io::geometry_msgs::Vector3Stamped, header, vector)
ROS_CODEC(rosbag_io::geometry_msgs::Accel, linear, angular)
ROS_CODEC(rosbag_io::geometry_msgs::AccelStamped, header, accel)
ROS_CODEC(rosbag_io::geometry_msgs::TransformStamped, header, child_frame_id, transform)
ROS_CODEC(rosbag_io::geometry_msgs::Wrench, force, torque)
ROS_CODEC(rosbag_io::geometry_msgs::WrenchStamped, header, wrench)
ROS_CODEC(rosbag_io::geometry_msgs::AccelWithCovariance, accel, covariance)
ROS_CODEC(rosbag_io::geometry_msgs::AccelWithCovarianceStamped, header, accel)
ROS_CODEC(rosbag_io::geometry_msgs::Point, x, y, z)
ROS_CODEC(rosbag_io::geometry_msgs::Pose, position, orientation)
ROS_CODEC(rosbag_io::geometry_msgs::PoseStamped, header, pose)
ROS_CODEC(rosbag_io::geometry_msgs::Point32, x, y, z)
ROS_CODEC(rosbag_io::geometry_msgs::Polygon, points)
ROS_CODEC(rosbag_io::geometry_msgs::PointStamped, header, point)
ROS_CODEC(rosbag_io::geometry_msgs::Pose2D, x, y, theta)
ROS_CODEC(rosbag_io::geometry_msgs::QuaternionStamped, header, quaternion)
ROS_CODEC(rosbag_io::geometry_msgs::PoseArray, header, poses)
ROS_CODEC(rosbag_io::geometry_msgs::TwistWithCovariance, twist, covariance)
ROS_CODEC(rosbag_io::geometry_msgs::TwistWithCovarianceStamped, header, twist)
ROS_CODEC(rosbag_io::geometry_msgs::Inertia, m, com, ixx, ixy, ixz, iyy, iyz, izz)
ROS_CODEC(rosbag_io::geometry_msgs::InertiaStamped, header, inertia)
ROS_CODEC(rosbag_io::geometry_msgs::PoseWithCovariance, pose, covariance)
ROS_CODEC(rosbag_io::geometry_msgs::PolygonStamped, header, polygon)
ROS_CODEC(rosbag_io::geometry_msgs::PoseWithCovarianceStamped, header, pose)

// nav_msgs
ROS_CODEC(rosbag_io::nav_msgs::GridCells, header, cell_width, cell_height, cells)
ROS_CODEC(rosbag_io::nav_msgs::MapMetaData, map_load_time, resolution, width, height, origin)
ROS_CODEC(rosbag_io::nav_msgs::OccupancyGrid, header, info, data)
ROS_CODEC(rosbag_io::nav_msgs::Odometry, header, child_frame_id, pose, twist)
ROS_CODEC(rosbag_io::nav_msgs::Path, header, poses)

// rosgraph_msgs
ROS_CODEC(rosbag_io::rosgraph_msgs::Clock, clock)
ROS_CODEC(rosbag_io::rosgraph_msgs::TopicStatistics, topic, node_pub, node_sub, window_start, window_stop, delivered_msgs, dropped_msgs, traffic, period_mean, period_stddev, period_max, stamp_age_mean, stamp_age_stddev, stamp_age_max)
ROS_CODEC(rosbag_io::rosgraph_msgs::Log, header, level, name, msg, file, function, line, topics)

// sensor_msgs
ROS_CODEC(rosbag_io::sensor_msgs::Range, header, radiation_type, field_of_view, min_range, max_range, range)
ROS_CODEC(rosbag_io::sensor_msgs::LaserEcho, echoes)
ROS_CODEC(rosbag_io::sensor_msgs::RelativeHumidity, header, relative_humidity, variance)
ROS_CODEC(rosbag_io::sensor_msgs::ChannelFloat32, name, values)
ROS_CODEC(rosbag_io::sensor_msgs::PointCloud, header, points, channels)
ROS_CODEC(rosbag_io::sensor_msgs::MultiDOFJointState, header, joint_names, transforms, twist, wrench)
ROS_CODEC(rosbag_io::sensor_msgs::CompressedImage, header, format, data)
ROS_CODEC(rosbag_io::sensor_msgs::PointField, name, offset, datatype, count)
ROS_CODEC(rosbag_io::sensor_msgs::Joy, header, axes, buttons)
ROS_CODEC(rosbag_io::sensor_msgs::JoyFeedback, type, id, intensity)
ROS_CODEC(rosbag_io::sensor_msgs::JoyFeedbackArray, array)
ROS_CODEC(rosbag_io::sensor_msgs::FluidPressure, header, fluid_pressure, variance)
ROS_CODEC(rosbag_io::sensor_msgs::LaserScan, header, angle_min, angle_max, angle_increment, time_increment, scan_time, range_min, range_max, ranges, intensities)
ROS_CODEC(rosbag_io::sensor_msgs::RegionOfInterest, x_offset, y_offset, height, width, do_rectify)
ROS_CODEC(rosbag_io::sensor_msgs::Imu, header, orientation, orientation_covariance, angular_velocity, angular_velocity_covariance, linear_acceleration, linear_acceleration_covariance)
ROS_CODEC(rosbag_io::sensor_msgs::Illuminance, header, illuminance, variance)
ROS_CODEC(rosbag_io::sensor_msgs::MagneticField, header, magnetic_field, magnetic_field_covariance)
ROS_CODEC(rosbag_io::sensor_msgs::CameraInfo, header, height, width, distortion_model, D, K, R, P, binning_x, binning_y, roi)
ROS_CODEC(rosbag_io::sensor_msgs::MultiEchoLaserScan, header, angle_min, angle_max, angle_increment, time_increment, scan_time, range_min, range_max, ranges, intensities)
ROS_CODEC(rosbag_io::sensor_msgs::TimeReference, header, time_ref, source)
ROS_CODEC(rosbag_io::sensor_msgs::Image, header, height, width, encoding, is_bigendian, step, data)
ROS_CODEC(rosbag_io::sensor_msgs::NavSatStatus, status, service)
ROS_CODEC(rosbag_io::sensor_msgs::NavSatFix, header, status, latitude, longitude, altitude, position_covariance, position_covariance_type)
ROS_CODEC(rosbag_io::sensor_msgs::BatteryState, header, voltage, temperature, current, charge, capacity, design_capacity, percentage, power_supply_status, power_supply_health, power_supply_technology, present, cell_voltage, cell_temperature, location, serial_number)
ROS_CODEC(rosbag_io::sensor_msgs::Temperature, header, temperature, variance)
ROS_CODEC(rosbag_io::sensor_msgs::PointCloud2, header, height, width, fields, is_bigendian, point_step, row_step, data, is_dense)
ROS_CODEC(rosbag_io::sensor_msgs::JointState, header, name, position, velocity, effort)

// shape_msgs
ROS_CODEC(rosbag_io::shape_msgs::SolidPrimitive, type, dimensions)
ROS_CODEC(rosbag_io::shape_msgs::Plane, coef)
ROS_CODEC(rosbag_io::shape_msgs::MeshTriangle, vertex_indices)
ROS_CODEC(rosbag_io::shape_msgs::Mesh, triangles, vertices)

// stereo_msgs
ROS_CODEC(rosbag_io::stereo_msgs::DisparityImage, header, image, f, T, valid_window, min_disparity, max_disparity, delta_d)

// tf
ROS_CODEC(rosbag_io::tf::tfMessage, transforms)

// tf2_msgs
ROS_CODEC(rosbag_io::tf2_msgs::TFMessage, transforms)
ROS_CODEC(rosbag_io::tf2_msgs::TF2Error, error, error_string)

// trajectory_msgs
ROS_CODEC(rosbag_io::trajectory_msgs::MultiDOFJointTrajectoryPoint, transforms, velocities, accelerations, time_from_start)
ROS_CODEC(rosbag_io::trajectory_msgs::JointTrajectoryPoint, positions, velocities, accelerations, effort, time_from_start)
ROS_CODEC(rosbag_io::trajectory_msgs::JointTrajectory, header, joint_names, points)
ROS_CODEC(rosbag_io::trajectory_msgs::MultiDOFJointTrajectory, header, joint_names, points)

// visualization_msgs
ROS_CODEC(rosbag_io::visualization_msgs::MenuEntry, id, parent_id, title, command, command_type)
ROS_CODEC(rosbag_io::visualization_msgs::Marker, header, ns, id, type, action, pose, scale, color, lifetime, frame_locked, points, colors, text, mesh_resource, mesh_use_embedded_materials)
ROS_CODEC(rosbag_io::visualization_msgs::InteractiveMarkerControl, name, orientation, orientation_mode, interaction_mode, always_visible, markers, independent_marker_orientation, description)
ROS_CODEC(rosbag_io::visualization_msgs::InteractiveMarker, header, pose, name, description, scale, menu_entries, controls)
ROS_CODEC(rosbag_io::visualization_msgs::InteractiveMarkerPose, header, pose, name)
ROS_CODEC(rosbag_io::visualization_msgs::InteractiveMarkerUpdate, server_id, seq_num, type, markers, poses, erases)
ROS_CODEC(rosbag_io::visualization_msgs::ImageMarker, header, ns, id, type, action, position, scale, outline_color, filled, fill_color, lifetime, points, outline_colors)
ROS_CODEC(rosbag_io::visualization_msgs::InteractiveMarkerFeedback, header, client_id, marker_name, control_name, event_type, pose, menu_entry_id, mouse_point, mouse_point_valid)
ROS_CODEC(rosbag_io::visualization_msgs::MarkerArray, markers)
ROS_CODEC(rosbag_io::visualization_msgs::InteractiveMarkerInit, server_id, seq_num, markers)
