/*
 * Copyright (c) 2026, Perception for Autonomous Driving Lab,
 * Institute for Autonomous Driving, Universität der Bundeswehr München
 * All rights reserved.
 *
 * Author: Bianca Forkel
 *
 * This file is part of the sensor_calib_tas package.
 * Licensed under the BSD 3-Clause License.
 * See the LICENSE file in the project root for full license information.
 */

#pragma once

#define PCL_NO_PRECOMPILE

#include <cstdint>
#include <map>
#include <vector>

#include <pcl/point_cloud.h>
#include <Eigen/Geometry>

#include "pcl_point_type.h"

using ReferencePointID = std::uint8_t;
using CartesianCoordinate = Eigen::Vector3d;

struct LiDARReferencePointConfig
{
    double radius;
    CartesianCoordinate position;
};

struct HolePatternDetectorCoreConfig
{
    double plane_distance_threshold{0.05};
    int max_angle_to_upright{5};
    double cluster_tolerance{0.3};
    int min_num_points_on_board{100};
    int max_num_points_on_board{7000};
    double depth_tolerance{0.05};
    double width_tolerance{0.1};
    double height_tolerance{0.4};
    int normal_tolerance{20};
    double min_distance_between_edge_points{0.15};
    double max_distance_between_edge_points{0.3};
    double r_limit{0.1};
};

struct BoundingBox
{
    Eigen::Vector3f position{Eigen::Vector3f::Zero()};
    Eigen::Matrix3f rotation{Eigen::Matrix3f::Identity()};
    double large_side_length{0.0};
    double small_side_length{0.0};
    double depth{0.0};
    bool is_board{false};
};

struct HolePatternDetectorResult
{
    bool success{false};
    pcl::PointCloud<pcl::PointXYZR> board_cloud;
    pcl::PointCloud<pcl::PointXYZR> edge_points;
    Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
    std::map<ReferencePointID, Eigen::Vector3d> lidar_predicted_holes;
    std::vector<BoundingBox> bounding_boxes;
};
