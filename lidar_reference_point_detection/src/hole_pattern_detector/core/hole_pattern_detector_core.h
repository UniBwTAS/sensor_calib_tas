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

#include <map>
#include <vector>

#include <pcl/point_cloud.h>
#include <Eigen/Geometry>

#include "pcl_point_type.h"
#include "types.h"

class HolePatternDetectorCore
{
  public:
    HolePatternDetectorCore() noexcept;

    void setConfig(const HolePatternDetectorCoreConfig& config) noexcept;
    void setBoardConfig(const std::map<ReferencePointID, LiDARReferencePointConfig>& lidar_reference_points,
                        const double board_width,
                        const double board_height);

    HolePatternDetectorResult process(const pcl::PointCloud<pcl::PointXYZR>::ConstPtr& point_cloud,
                                      const Eigen::Isometry3d& lidar_from_base_link) const noexcept;

  private:
    bool findCalibrationBoard(const pcl::PointCloud<pcl::PointXYZR>::ConstPtr& point_cloud,
                              pcl::PointCloud<pcl::PointXYZR>& board_cloud,
                              std::vector<BoundingBox>& bounding_boxes,
                              const Eigen::Isometry3d& lidar_from_base_link) const noexcept;
    bool detectEdgePoints(const pcl::PointCloud<pcl::PointXYZR>& board_cloud,
                          pcl::PointCloud<pcl::PointXYZR>& edge_points) const noexcept;
    bool determineHolePositions(const pcl::PointCloud<pcl::PointXYZR>& edge_points,
                                Eigen::Vector3d& translation,
                                Eigen::Quaterniond& rotation,
                                std::map<ReferencePointID, Eigen::Vector3d>& lidar_predicted_holes,
                                const Eigen::Isometry3d& lidar_from_base_link) const noexcept;

    HolePatternDetectorCoreConfig config_;
    std::map<ReferencePointID, LiDARReferencePointConfig> lidar_reference_points_;
    double board_width_{0.0};
    double board_height_{0.0};
};
