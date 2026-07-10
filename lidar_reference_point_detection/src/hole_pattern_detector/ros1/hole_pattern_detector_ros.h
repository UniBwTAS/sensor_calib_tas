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

#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>

#include <Eigen/Geometry>

#include <XmlRpcValue.h>
#include <dynamic_reconfigure/server.h>
#include <ros/ros.h>
#include <std_msgs/Header.h>
#include <sensor_calib_msgs/CartesianPointMeasurements.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <lidar_reference_point_detection/HolePatternDetectorConfig.h>

#include "../core/hole_pattern_detector_core.h"

class HolePatternDetectorROS
{
  public:
    HolePatternDetectorROS(ros::NodeHandle& nh) noexcept;

  private:
    void parseBoardConfig() noexcept;
    double xmlRpcGetDoubleWithDefault(const XmlRpc::XmlRpcValue& xmlValue,
                                      const std::string& field,
                                      const double defaultValue) const noexcept;
    void reconfigure(lidar_reference_point_detection::HolePatternDetectorConfig& config, uint32_t level) noexcept;
    void callbackPointCloud(const pcl::PointCloud<pcl::PointXYZR>::ConstPtr& point_cloud) noexcept;
    void callbackGnssMeasurements(const sensor_calib_msgs::CartesianPointMeasurements::ConstPtr& msg) noexcept;
    std::optional<Eigen::Vector3d> autoCropCenter() const noexcept;
    void cropPointCloud(pcl::PointCloud<pcl::PointXYZR>::ConstPtr& cloud) const noexcept;
    bool getLiDARPoseFromTF(const std::string& frame_id) noexcept;
    void visualizeClusterBoundingBox(const BoundingBox& bbox, const std_msgs::Header& header, int id) noexcept;
    void publishResults(const HolePatternDetectorResult& result, const std_msgs::Header& header) noexcept;
    void publishStatus(const std::string& text) noexcept;
    void publishEmptyDetections(const std_msgs::Header& header) noexcept;

    ros::NodeHandle nh_;

    std::map<ReferencePointID, LiDARReferencePointConfig> lidar_reference_points_;
    std::map<int, Eigen::Vector3d> gnss_antennas_board_;
    mutable std::mutex board_center_mutex_;
    std::optional<Eigen::Vector3d> board_center_base_link_;
    ros::Time board_center_stamp_;
    Eigen::Isometry3d lidar_from_base_link_{Eigen::Isometry3d::Identity()};
    bool lidar_from_base_link_valid_{false};
    HolePatternDetectorCore core_;
    int max_num_input_points_{0};
    bool auto_crop_from_gnss_{false};
    double auto_crop_window_xy_{5.0};
    double auto_crop_window_z_{1.0};
    bool crop_in_base_link_{false};
    double min_x_{-1000.0};
    double max_x_{1000.0};
    double min_y_{-1000.0};
    double max_y_{1000.0};
    double min_z_{-1000.0};
    double max_z_{1000.0};

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_{tf_buffer_};
    tf2_ros::TransformBroadcaster transform_broadcaster_;

    dynamic_reconfigure::Server<lidar_reference_point_detection::HolePatternDetectorConfig> reconfigure_server_;
    ros::Subscriber point_cloud_sub_;
    ros::Subscriber gnss_measurements_sub_;
    ros::Publisher pub_cartesian_;
    ros::Publisher pub_marker_;
    ros::Publisher pub_edge_points_;
    ros::Publisher pub_board_;
    ros::Publisher pub_debug_marker_;
    ros::Publisher pub_status_;
    ros::Publisher pub_filtered_cloud_;
};
