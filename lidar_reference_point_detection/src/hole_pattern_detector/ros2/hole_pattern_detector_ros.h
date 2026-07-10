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

#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <sensor_calib_msgs/msg/cartesian_point_measurements.hpp>

#include "../core/hole_pattern_detector_core.h"

class HolePatternDetectorROS2 : public rclcpp::Node
{
  public:
    HolePatternDetectorROS2(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  private:
    void parseBoardConfig() noexcept;
    rcl_interfaces::msg::SetParametersResult reconfigure(const std::vector<rclcpp::Parameter>& parameters) noexcept;
    void callbackPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void callbackGnssMeasurements(const sensor_calib_msgs::msg::CartesianPointMeasurements::SharedPtr msg) noexcept;
    std::optional<Eigen::Vector3d> autoCropCenter() noexcept;
    bool getLiDARPoseFromTF(const std::string& frame_id) noexcept;
    void visualizeClusterBoundingBox(const BoundingBox& bbox, const std_msgs::msg::Header& header, int id) noexcept;
    void publishEmptyDetections(const std_msgs::msg::Header& header) noexcept;
    void publishStatus(const std::string& text) noexcept;
    void publishResults(const HolePatternDetectorResult& result, const std_msgs::msg::Header& header) noexcept;
    void cropPointCloud(pcl::PointCloud<pcl::PointXYZR>::Ptr& cloud) noexcept;
    pcl::PointCloud<pcl::PointXYZR>::Ptr fromPointCloud2(const sensor_msgs::msg::PointCloud2::SharedPtr msg) const noexcept;
    sensor_msgs::msg::PointCloud2 toPointCloud2(const pcl::PointCloud<pcl::PointXYZR>& cloud,
                                                const std_msgs::msg::Header& header) const;

    HolePatternDetectorCore core_;
    std::map<ReferencePointID, LiDARReferencePointConfig> lidar_reference_points_;
    std::map<int, Eigen::Vector3d> gnss_antennas_board_;
    mutable std::mutex board_center_mutex_;
    std::optional<Eigen::Vector3d> board_center_base_link_;
    rclcpp::Time board_center_stamp_{0, 0, RCL_ROS_TIME};
    Eigen::Isometry3d lidar_from_base_link_{Eigen::Isometry3d::Identity()};
    bool lidar_from_base_link_valid_{false};

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> transform_broadcaster_;

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
    rclcpp::CallbackGroup::SharedPtr point_cloud_cb_group_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_sub_;
    rclcpp::Subscription<sensor_calib_msgs::msg::CartesianPointMeasurements>::SharedPtr gnss_measurements_sub_;
    rclcpp::Publisher<sensor_calib_msgs::msg::CartesianPointMeasurements>::SharedPtr pub_cartesian_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_marker_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_edge_points_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_board_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_filtered_cloud_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_debug_marker_;
};
