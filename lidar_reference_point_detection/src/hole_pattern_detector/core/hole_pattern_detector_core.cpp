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

#define PCL_NO_PRECOMPILE

#include <cmath>

#include <ceres/version.h>
#include <pcl/common/distances.h>
#include <pcl/features/moment_of_inertia_estimation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/kdtree/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/console/print.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <Eigen/Geometry>

#include "cost_functors.hpp"

#include "hole_pattern_detector_core.h"

HolePatternDetectorCore::HolePatternDetectorCore() noexcept
{
    pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);
}

void HolePatternDetectorCore::setConfig(const HolePatternDetectorCoreConfig& config) noexcept
{
    config_ = config;
}

void HolePatternDetectorCore::setBoardConfig(
    const std::map<ReferencePointID, LiDARReferencePointConfig>& lidar_reference_points,
    const double board_width,
    const double board_height)
{
    lidar_reference_points_ = lidar_reference_points;
    board_width_ = board_width;
    board_height_ = board_height;
}

HolePatternDetectorResult HolePatternDetectorCore::process(const pcl::PointCloud<pcl::PointXYZR>::ConstPtr& point_cloud,
                                                           const Eigen::Isometry3d& lidar_from_base_link) const noexcept
{
    HolePatternDetectorResult result;

    if (!findCalibrationBoard(point_cloud, result.board_cloud, result.bounding_boxes, lidar_from_base_link))
        return result;

    if (!detectEdgePoints(result.board_cloud, result.edge_points))
        return result;

    if (!determineHolePositions(result.edge_points,
                                result.translation,
                                result.rotation,
                                result.lidar_predicted_holes,
                                lidar_from_base_link))
        return result;

    result.success = true;
    return result;
}

bool HolePatternDetectorCore::findCalibrationBoard(const pcl::PointCloud<pcl::PointXYZR>::ConstPtr& point_cloud,
                                                   pcl::PointCloud<pcl::PointXYZR>& board_cloud,
                                                   std::vector<BoundingBox>& bounding_boxes,
                                                   const Eigen::Isometry3d& lidar_from_base_link) const noexcept
{
    pcl::PointCloud<pcl::PointXYZR>::Ptr input_cloud = point_cloud->makeShared();
    pcl::PointCloud<pcl::PointXYZR>::Ptr tmp_cloud(new pcl::PointCloud<pcl::PointXYZR>);

    pcl::PointCloud<pcl::PointXYZR>::Ptr plane_cloud(new pcl::PointCloud<pcl::PointXYZR>);
    pcl::SACSegmentation<pcl::PointXYZR> plane_segmentation;
    plane_segmentation.setModelType(pcl::SACMODEL_PARALLEL_PLANE);
    plane_segmentation.setMethodType(pcl::SAC_RANSAC);
    const Eigen::Vector3f up_vector = lidar_from_base_link.rotation().col(2).cast<float>();
    plane_segmentation.setAxis(up_vector);
    plane_segmentation.setEpsAngle(config_.max_angle_to_upright * M_PI / 180.0);
    plane_segmentation.setDistanceThreshold(config_.plane_distance_threshold);
    plane_segmentation.setMaxIterations(1000);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ExtractIndices<pcl::PointXYZR> plane_extract;

    pcl::PointCloud<pcl::PointXYZR>::Ptr cluster_cloud(new pcl::PointCloud<pcl::PointXYZR>);
    pcl::search::KdTree<pcl::PointXYZR>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZR>(false));  // unsorted; order is irrelevant for clustering
    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZR> ec;
    ec.setClusterTolerance(config_.cluster_tolerance);
    ec.setMinClusterSize(config_.min_num_points_on_board);
    ec.setMaxClusterSize(config_.max_num_points_on_board);
    ec.setSearchMethod(tree);

    pcl::MomentOfInertiaEstimation<pcl::PointXYZR> feature_extractor;
    pcl::PointXYZR obb_min_pt, obb_max_pt, obb_position;
    Eigen::Matrix3f obb_rotation;

    bool found_board = false;

    while (input_cloud->size() > config_.min_num_points_on_board)
    {

        plane_segmentation.setInputCloud(input_cloud);
        plane_segmentation.segment(*inliers, *coefficients);
        if (inliers->indices.size() < config_.min_num_points_on_board)
            break;

        plane_extract.setInputCloud(input_cloud);
        plane_extract.setIndices(inliers);
        plane_extract.setNegative(false);
        plane_extract.filter(*plane_cloud);

        tree->setInputCloud(plane_cloud);
        ec.setInputCloud(plane_cloud);
        cluster_indices.clear();  // extract() only appends; drop stale indices
        ec.extract(cluster_indices);

        for (auto it = cluster_indices.begin(); it != cluster_indices.end(); ++it)
        {
            for (const auto& index : it->indices)
                cluster_cloud->push_back((*plane_cloud)[index]);

            found_board = true;

            feature_extractor.setInputCloud(cluster_cloud);
            feature_extractor.compute();
            feature_extractor.getOBB(obb_min_pt, obb_max_pt, obb_position, obb_rotation);
            const double large_side_length = std::abs(obb_max_pt.x - obb_min_pt.x);
            const double small_side_length = std::abs(obb_max_pt.y - obb_min_pt.y);
            const double depth = std::abs(obb_max_pt.z - obb_min_pt.z);

            const Eigen::Vector3f obb_x = obb_rotation.col(0);
            const Eigen::Vector3f obb_y = obb_rotation.col(1);
            double width, height;
            if (std::atan2(obb_y.cross(up_vector).norm(), obb_y.dot(up_vector)) <
                std::atan2(obb_x.cross(up_vector).norm(), obb_x.dot(up_vector)))
            {
                height = small_side_length;
                width = large_side_length;
            }
            else
            {
                height = large_side_length;
                width = small_side_length;
            }

            if (depth > 2 * config_.plane_distance_threshold + config_.depth_tolerance)
                found_board = false;
            if (width > board_width_ + config_.width_tolerance || width < board_width_ - config_.width_tolerance)
                found_board = false;
            if (height > board_height_ + config_.height_tolerance || height < board_height_ - config_.height_tolerance)
                found_board = false;

            const Eigen::Vector3f obb_normal = obb_rotation.col(2);
            const Eigen::Vector3f obb_to_lidar = obb_position.getVector3fMap();
            const double angle = std::atan2(obb_normal.cross(obb_to_lidar).norm(), obb_normal.dot(obb_to_lidar));
            if (config_.normal_tolerance != 360 && angle > config_.normal_tolerance * M_PI / 180.0 &&
                std::abs(angle - M_PI) > config_.normal_tolerance * M_PI / 180.0)
            {
                found_board = false;
            }

            BoundingBox bbox;
            bbox.position = obb_position.getVector3fMap();
            bbox.rotation = obb_rotation;
            bbox.large_side_length = large_side_length;
            bbox.small_side_length = small_side_length;
            bbox.depth = depth;
            bbox.is_board = found_board;
            bounding_boxes.push_back(bbox);

            if (found_board)
                break;
            cluster_cloud->clear();
        }

        if (found_board)
        {
            board_cloud = *cluster_cloud;
            break;
        }

        plane_extract.setNegative(true);
        plane_extract.filter(*tmp_cloud);
        input_cloud->swap(*tmp_cloud);

    }

    return found_board;
}

bool HolePatternDetectorCore::detectEdgePoints(const pcl::PointCloud<pcl::PointXYZR>& board_cloud,
                                               pcl::PointCloud<pcl::PointXYZR>& edge_points) const noexcept
{
    std::map<uint16_t, pcl::PointCloud<pcl::PointXYZR>> rings;
    for (const pcl::PointXYZR& p : board_cloud.points)
        rings[p.ring].push_back(p);

    for (const auto& rings_elem : rings)
    {
        const pcl::PointCloud<pcl::PointXYZR>& ring = rings_elem.second;
        for (auto pt = ring.begin() + 1; pt < ring.end() - 1; pt++)
        {
            const pcl::PointXYZR& prev = *(pt - 1);
            const pcl::PointXYZR& succ = *(pt + 1);
            const float distance = std::max(pcl::euclideanDistance(prev, *pt), pcl::euclideanDistance(*pt, succ));
            if (distance >= config_.min_distance_between_edge_points &&
                distance <= config_.max_distance_between_edge_points)
            {
                edge_points.push_back(*pt);
            }
        }
    }

    return edge_points.size() >= 2 * lidar_reference_points_.size();
}

bool HolePatternDetectorCore::determineHolePositions(const pcl::PointCloud<pcl::PointXYZR>& edge_points,
                                                     Eigen::Vector3d& translation,
                                                     Eigen::Quaterniond& rotation,
                                                     std::map<ReferencePointID, Eigen::Vector3d>& lidar_predicted_holes,
                                                     const Eigen::Isometry3d& lidar_from_base_link) const noexcept
{
    ceres::Problem optimization_problem;
    optimization_problem.AddParameterBlock(translation.data(), 3);
#if CERES_VERSION_MAJOR >= 2
    optimization_problem.AddParameterBlock(rotation.coeffs().data(), 4);
    optimization_problem.SetManifold(rotation.coeffs().data(), new ceres::EigenQuaternionManifold());
#else
    optimization_problem.AddParameterBlock(rotation.coeffs().data(), 4, new ceres::EigenQuaternionParameterization());
#endif

    {
        // Initialize translation as centroid of edge points - may not be perfect for all of calibration targets.
        int i = 0;
        Eigen::Vector3d mean{Eigen::Vector3d::Zero()};
        for (const pcl::PointXYZR& p : edge_points)
        {
            optimization_problem.AddResidualBlock(new EdgePointError::CostFunction(new EdgePointError(
                                                      p.x, p.y, p.z, lidar_reference_points_, config_.r_limit)),
                                                  nullptr,
                                                  translation.data(),
                                                  rotation.coeffs().data());
            i++;
            mean.x() += p.x;
            mean.y() += p.y;
            mean.z() += p.z;
        }
        mean /= i;
        translation = mean;
    }

    {
        const Eigen::Vector3d up_vector = lidar_from_base_link.rotation().col(2);
        const Eigen::Vector3d z = -translation.normalized();
        const Eigen::Vector3d y = up_vector;
        const Eigen::Vector3d x = y.cross(z);

        Eigen::Matrix3d rot;
        rot.col(0) = x;
        rot.col(1) = y;
        rot.col(2) = z;
        rotation = Eigen::Quaterniond(rot);
        rotation.normalize();
    }

    ceres::Solver::Options solve_options;
    solve_options.linear_solver_type = ceres::LinearSolverType::SPARSE_NORMAL_CHOLESKY;
    solve_options.max_num_iterations = 500;

    ceres::Solver::Summary summary;
    ceres::Solve(solve_options, &optimization_problem, &summary);
    if (summary.termination_type != ceres::CONVERGENCE)
        return false;

    const Eigen::Isometry3d lidar_from_board = Eigen::Translation3d(translation) * Eigen::Isometry3d(rotation);
    for (const auto& reference_point_elem : lidar_reference_points_)
    {
        const CartesianCoordinate& board_hole_position = reference_point_elem.second.position;
        lidar_predicted_holes[reference_point_elem.first] = lidar_from_board * board_hole_position;
    }
    return true;
}
