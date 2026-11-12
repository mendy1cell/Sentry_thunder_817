/**
 * This file is part of rosbag_io, a lightweight rosbag I/O and conversion library.
 * Copyright (C) 2026 Yingjie Huang
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include "rosbag_io/message/decoded_messages.hpp"
#include "rosbag_io/serialization/cdr_serialization.hpp"

CDR_CODEC(rosbag_io::message::Time, sec, nanosec)
CDR_CODEC(rosbag_io::message::Header, stamp, frame_id)
CDR_CODEC(rosbag_io::message::Vector3, x, y, z)
CDR_CODEC(rosbag_io::message::Quaternion, x, y, z, w)
CDR_CODEC(rosbag_io::message::Point, x, y, z)
CDR_CODEC(rosbag_io::message::Pose, position, orientation)
CDR_CODEC(rosbag_io::message::PoseWithCovariance, pose, covariance)
CDR_CODEC(rosbag_io::message::Twist, linear, angular)
CDR_CODEC(rosbag_io::message::TwistWithCovariance, twist, covariance)
CDR_CODEC(rosbag_io::message::PointField, name, offset, datatype, count)
CDR_CODEC(rosbag_io::message::PointCloud2, header, height, width, fields, is_bigendian, point_step, row_step, data, is_dense)
CDR_CODEC(rosbag_io::message::Imu, header, orientation, orientation_covariance, angular_velocity, angular_velocity_covariance, linear_acceleration, linear_acceleration_covariance)
CDR_CODEC(rosbag_io::message::Odometry, header, child_frame_id, pose, twist)
CDR_CODEC(rosbag_io::message::CompressedImage, header, format, data)
CDR_CODEC(rosbag_io::message::Image, header, height, width, encoding, is_bigendian, step, data)
CDR_CODEC(rosbag_io::message::NavSatStatus, status, service)
CDR_CODEC(rosbag_io::message::NavSatFix, header, status, latitude, longitude, altitude, position_covariance, position_covariance_type)
CDR_CODEC(rosbag_io::message::LivoxPoint, offset_time, x, y, z, reflectivity, tag, line)
CDR_CODEC(rosbag_io::message::LivoxCustomMessage, header, timebase, point_num, lidar_id, reserved, points)
