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

#include <algorithm>
#include <cstdlib>

#include <Eigen/Geometry>

#include <XmlRpcException.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/TransformStamped.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_eigen/tf2_eigen.h>
#include <visualization_msgs/Marker.h>

#include <std_msgs/String.h>

#include <sensor_calib_msgs/CartesianPointMeasurement.h>
#include <sensor_calib_msgs/CartesianPointMeasurements.h>

#include "hole_pattern_detector_ros.h"

HolePatternDetectorROS::HolePatternDetectorROS(ros::NodeHandle& nh) noexcept : nh_(nh), reconfigure_server_(nh_)
{
    parseBoardConfig();

    pub_cartesian_ = nh_.advertise<sensor_calib_msgs::CartesianPointMeasurements>("detections", 1);
    pub_marker_ = nh_.advertise<visualization_msgs::Marker>("detection_markers", 10, false);
    pub_edge_points_ = nh_.advertise<pcl::PointCloud<pcl::PointXYZR>>("edge_points", 1, false);
    pub_board_ = nh_.advertise<pcl::PointCloud<pcl::PointXYZR>>("segmented_board", 1, false);
    pub_debug_marker_ = nh_.advertise<visualization_msgs::Marker>("debug_markers", 50, false);
    pub_status_ = nh_.advertise<std_msgs::String>("detection_status", 1, false);
    pub_filtered_cloud_ = nh_.advertise<pcl::PointCloud<pcl::PointXYZR>>("pointcloud_xyz_filtered", 1, false);

    reconfigure_server_.setCallback(boost::bind(&HolePatternDetectorROS::reconfigure, this, _1, _2));

    point_cloud_sub_ = nh_.subscribe<pcl::PointCloud<pcl::PointXYZR>>(
        "point_cloud", 1, &HolePatternDetectorROS::callbackPointCloud, this);
    gnss_measurements_sub_ = nh_.subscribe<sensor_calib_msgs::CartesianPointMeasurements>(
        "gnss_measurements", 1, &HolePatternDetectorROS::callbackGnssMeasurements, this);
}

void HolePatternDetectorROS::parseBoardConfig() noexcept
{
    double board_width = 0.0;
    double board_height = 0.0;
    XmlRpc::XmlRpcValue board_config;
    if (!nh_.getParam("board_config", board_config))
    {
        ROS_FATAL("Failed to get parameter 'board_config'");
        ros::shutdown();
        std::exit(-1);
    }

    try
    {
        ROS_ASSERT(board_config.getType() == XmlRpc::XmlRpcValue::TypeArray);

        for (int32_t i = 0; i < board_config.size(); i++)
        {
            ROS_ASSERT(board_config[i].getType() == XmlRpc::XmlRpcValue::TypeStruct);
            const XmlRpc::XmlRpcValue& board_description = board_config[i];

            if (board_description.hasMember("gnss_antennas") &&
                board_description["gnss_antennas"].getType() == XmlRpc::XmlRpcValue::TypeArray)
            {
                const XmlRpc::XmlRpcValue& gnss_antennas = board_description["gnss_antennas"];
                for (int32_t j = 0; j < gnss_antennas.size(); j++)
                {
                    if (!gnss_antennas[j].hasMember("id"))
                        continue;
                    const int id = gnss_antennas[j]["id"];
                    gnss_antennas_board_[id] = Eigen::Vector3d(xmlRpcGetDoubleWithDefault(gnss_antennas[j], "x", 0),
                                                               xmlRpcGetDoubleWithDefault(gnss_antennas[j], "y", 0),
                                                               xmlRpcGetDoubleWithDefault(gnss_antennas[j], "z", 0));
                }
            }

            if (!board_description.hasMember("lidar_reference_points"))
                continue;

            ROS_ASSERT(board_description["lidar_reference_points"].getType() == XmlRpc::XmlRpcValue::TypeArray);
            const XmlRpc::XmlRpcValue& member_lidar_reference_points = board_description["lidar_reference_points"];

            for (int32_t j = 0; j < member_lidar_reference_points.size(); j++)
            {
                ROS_ASSERT(member_lidar_reference_points[j].getType() == XmlRpc::XmlRpcValue::TypeStruct);
                const XmlRpc::XmlRpcValue& lidar_reference_point = member_lidar_reference_points[j];

                ROS_ASSERT(lidar_reference_point["id"].getType() == XmlRpc::XmlRpcValue::TypeInt);
                const int id = lidar_reference_point["id"];
                lidar_reference_points_[id].position.x() = xmlRpcGetDoubleWithDefault(lidar_reference_point, "x", 0);
                lidar_reference_points_[id].position.y() = xmlRpcGetDoubleWithDefault(lidar_reference_point, "y", 0);
                lidar_reference_points_[id].position.z() = xmlRpcGetDoubleWithDefault(lidar_reference_point, "z", 0);
                lidar_reference_points_[id].radius =
                    xmlRpcGetDoubleWithDefault(lidar_reference_point, "size", 0.24) / 2;
            }

            board_width = xmlRpcGetDoubleWithDefault(board_description, "width", 0);
            board_height = xmlRpcGetDoubleWithDefault(board_description, "height", 0);
        }
    }
    catch (XmlRpc::XmlRpcException e)
    {
        ROS_FATAL_STREAM("Error parsing board config: " << e.getMessage().c_str());
        ros::shutdown();
        std::exit(-1);
    }
    core_.setBoardConfig(lidar_reference_points_, board_width, board_height);
}

// from apriltag_ros/common_functions.cpp
// see https://docs.ros.org/en/noetic/api/apriltag_ros/html/common__functions_8cpp_source.html
double HolePatternDetectorROS::xmlRpcGetDoubleWithDefault(const XmlRpc::XmlRpcValue& xmlValue,
                                                          const std::string& field,
                                                          const double defaultValue) const noexcept
{
    if (xmlValue.hasMember(field))
    {
        ROS_ASSERT((xmlValue[field].getType() == XmlRpc::XmlRpcValue::TypeDouble) ||
                   (xmlValue[field].getType() == XmlRpc::XmlRpcValue::TypeInt));
        if (xmlValue[field].getType() == XmlRpc::XmlRpcValue::TypeInt)
        {
            const int tmp = xmlValue[field];
            return tmp;
        }
        return xmlValue[field];
    }
    return defaultValue;
}

void HolePatternDetectorROS::reconfigure(lidar_reference_point_detection::HolePatternDetectorConfig& config,
                                         uint32_t /*level*/) noexcept
{
    HolePatternDetectorCoreConfig core_config;
    core_config.plane_distance_threshold = config.plane_distance_threshold;
    core_config.max_angle_to_upright = config.max_angle_to_upright;
    core_config.cluster_tolerance = config.cluster_tolerance;
    core_config.min_num_points_on_board = config.min_num_points_on_board;
    core_config.max_num_points_on_board = config.max_num_points_on_board;
    core_config.depth_tolerance = config.depth_tolerance;
    core_config.width_tolerance = config.width_tolerance;
    core_config.height_tolerance = config.height_tolerance;
    core_config.normal_tolerance = config.normal_tolerance;
    core_config.min_distance_between_edge_points = config.min_distance_between_edge_points;
    core_config.max_distance_between_edge_points = config.max_distance_between_edge_points;
    core_config.r_limit = config.r_limit;
    max_num_input_points_ = config.max_num_input_points;
    auto_crop_from_gnss_ = config.auto_crop_from_gnss;
    auto_crop_window_xy_ = config.auto_crop_window_xy;
    auto_crop_window_z_ = config.auto_crop_window_z;
    crop_in_base_link_ = config.crop_in_base_link;
    min_x_ = config.min_x;
    max_x_ = config.max_x;
    min_y_ = config.min_y;
    max_y_ = config.max_y;
    min_z_ = config.min_z;
    max_z_ = config.max_z;
    core_.setConfig(core_config);
}

void HolePatternDetectorROS::callbackPointCloud(const pcl::PointCloud<pcl::PointXYZR>::ConstPtr& point_cloud) noexcept
{
    if (!lidar_from_base_link_valid_ && !getLiDARPoseFromTF(point_cloud->header.frame_id))
        return;

    std_msgs::Header header;
    header.frame_id = point_cloud->header.frame_id;
    header.stamp = pcl_conversions::fromPCL(point_cloud->header.stamp);

    const bool auto_crop_active = auto_crop_from_gnss_ && autoCropCenter().has_value();
    const std::string status_suffix = auto_crop_active ? " [auto crop]" : "";

    pcl::PointCloud<pcl::PointXYZR>::ConstPtr cloud = point_cloud;
    cropPointCloud(cloud);

    pub_filtered_cloud_.publish(*cloud);

    if (max_num_input_points_ > 0 && cloud->size() > static_cast<std::size_t>(max_num_input_points_))
    {
        ROS_WARN_THROTTLE(5,
                          "Crop box too wide for board detection (%zu points > %d), narrow the crop",
                          cloud->size(),
                          max_num_input_points_);
        publishStatus("crop too wide: " + std::to_string(cloud->size()) + " points > " +
                      std::to_string(max_num_input_points_) + ", detection skipped" + status_suffix);
        publishEmptyDetections(header);
        return;
    }

    const HolePatternDetectorResult result = core_.process(cloud, lidar_from_base_link_);

    visualization_msgs::Marker delete_marker;
    delete_marker.action = visualization_msgs::Marker::DELETEALL;
    pub_debug_marker_.publish(delete_marker);
    const bool any_board = std::any_of(
        result.bounding_boxes.begin(), result.bounding_boxes.end(), [](const BoundingBox& b) { return b.is_board; });
    int bbox_id = 0;
    for (const auto& bbox : result.bounding_boxes)
    {
        if (!any_board || bbox.is_board)
            visualizeClusterBoundingBox(bbox, header, bbox_id);
        ++bbox_id;
    }

    if (!result.success)
    {
        publishStatus("no board: " + std::to_string(cloud->size()) + " points, " +
                      std::to_string(result.bounding_boxes.size()) + " clusters" + status_suffix);
        publishEmptyDetections(header);
        return;
    }

    publishStatus("board detected: " + std::to_string(result.board_cloud.size()) + " points on board" + status_suffix);

    pcl::PointCloud<pcl::PointXYZR> board_cloud = result.board_cloud;
    board_cloud.header = point_cloud->header;
    pub_board_.publish(board_cloud);

    pcl::PointCloud<pcl::PointXYZR> edge_points = result.edge_points;
    edge_points.header = point_cloud->header;
    pub_edge_points_.publish(edge_points);

    publishResults(result, header);
}

void HolePatternDetectorROS::callbackGnssMeasurements(
    const sensor_calib_msgs::CartesianPointMeasurements::ConstPtr& msg) noexcept
{
    if (msg->measured_points.empty())
    {
        return;
    }

    std::vector<Eigen::Vector3d> measured;
    std::vector<Eigen::Vector3d> on_board;
    Eigen::Vector3d centroid{Eigen::Vector3d::Zero()};
    for (const auto& p : msg->measured_points)
    {
        const Eigen::Vector3d point(p.point.x, p.point.y, p.point.z);
        centroid += point;
        const auto antenna = gnss_antennas_board_.find(p.id);
        if (antenna != gnss_antennas_board_.end())
        {
            measured.push_back(point);
            on_board.push_back(antenna->second);
        }
    }
    centroid /= static_cast<double>(msg->measured_points.size());

    Eigen::Vector3d center = centroid;
    if (measured.size() >= 3)
    {
        Eigen::Matrix3Xd src(3, on_board.size());
        Eigen::Matrix3Xd dst(3, measured.size());
        for (std::size_t i = 0; i < measured.size(); ++i)
        {
            src.col(i) = on_board[i];
            dst.col(i) = measured[i];
        }
        const Eigen::Matrix4d measurement_from_board = Eigen::umeyama(src, dst, false);
        center = measurement_from_board.block<3, 1>(0, 3);
    }

    try
    {
        const Eigen::Isometry3d base_link_from_measurement = tf2::transformToEigen(
            tf_buffer_.lookupTransform("base_link", msg->header.frame_id, ros::Time(0), ros::Duration(0.1)));
        const std::lock_guard<std::mutex> lock(board_center_mutex_);
        board_center_base_link_ = base_link_from_measurement * center;
        board_center_stamp_ = msg->header.stamp;
    }
    catch (const std::exception& e)
    {
        ROS_WARN_THROTTLE(5, "Auto crop: no tf base_link->%s: %s", msg->header.frame_id.c_str(), e.what());
    }
}

std::optional<Eigen::Vector3d> HolePatternDetectorROS::autoCropCenter() const noexcept
{
    const std::lock_guard<std::mutex> lock(board_center_mutex_);
    if (!board_center_base_link_)
    {
        return std::nullopt;
    }
    if (ros::Time::now() - board_center_stamp_ > ros::Duration(30.0))
    {
        ROS_WARN_THROTTLE(5, "Auto crop: GNSS board position is stale, using the manual crop box");
        return std::nullopt;
    }
    return board_center_base_link_;
}

void HolePatternDetectorROS::cropPointCloud(pcl::PointCloud<pcl::PointXYZR>::ConstPtr& cloud) const noexcept
{
    const std::optional<Eigen::Vector3d> auto_center = auto_crop_from_gnss_ ? autoCropCenter() : std::nullopt;
    const bool crop_in_base_link = (auto_center.has_value() || crop_in_base_link_) && lidar_from_base_link_valid_;
    const Eigen::Isometry3f base_link_from_lidar =
        crop_in_base_link ? lidar_from_base_link_.inverse().cast<float>() : Eigen::Isometry3f::Identity();
    double min_x = min_x_;
    double max_x = max_x_;
    double min_y = min_y_;
    double max_y = max_y_;
    double min_z = min_z_;
    double max_z = max_z_;
    if (auto_center && crop_in_base_link)
    {
        min_x = auto_center->x() - auto_crop_window_xy_;
        max_x = auto_center->x() + auto_crop_window_xy_;
        min_y = auto_center->y() - auto_crop_window_xy_;
        max_y = auto_center->y() + auto_crop_window_xy_;
        min_z = auto_center->z() - auto_crop_window_z_;
        max_z = auto_center->z() + auto_crop_window_z_;
    }
    pcl::PointCloud<pcl::PointXYZR>::Ptr cropped(new pcl::PointCloud<pcl::PointXYZR>);
    cropped->header = cloud->header;
    cropped->reserve(cloud->size());
    for (const auto& p : *cloud)
    {
        if (p.x == 0.0f && p.y == 0.0f && p.z == 0.0f)
            continue;
        const Eigen::Vector3f q = base_link_from_lidar * Eigen::Vector3f(p.x, p.y, p.z);
        if (q.x() >= min_x && q.x() <= max_x && q.y() >= min_y && q.y() <= max_y && q.z() >= min_z &&
            q.z() <= max_z)
            cropped->push_back(p);
    }
    cloud = cropped;
}

bool HolePatternDetectorROS::getLiDARPoseFromTF(const std::string& frame_id) noexcept
{
    try
    {
        lidar_from_base_link_ =
            tf2::transformToEigen(tf_buffer_.lookupTransform(frame_id, "base_link", ros::Time(0), ros::Duration(0.5)));
        lidar_from_base_link_valid_ = true;
        return true;
    }
    catch (const std::exception&)
    {
        ROS_WARN_STREAM("Could not get tf from base_link to " << frame_id);
        return false;
    }
}

void HolePatternDetectorROS::visualizeClusterBoundingBox(const BoundingBox& bbox,
                                                         const std_msgs::Header& header,
                                                         int id) noexcept
{
    const Eigen::Vector3f obb_x = bbox.rotation.col(0);
    const Eigen::Vector3f obb_y = bbox.rotation.col(1);
    const Eigen::Vector3f obb_z = bbox.rotation.col(2);
    visualization_msgs::Marker marker;
    marker.header = header;
    marker.ns = bbox.is_board ? "board" : "candidates";
    marker.id = id;
    marker.type = visualization_msgs::Marker::LINE_STRIP;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.position.x = bbox.position.x();
    marker.pose.position.y = bbox.position.y();
    marker.pose.position.z = bbox.position.z();
    marker.pose.orientation.w = 1.0;
    marker.color.a = 1.0;
    marker.color.r = bbox.is_board ? 0.0 : 1.0;
    marker.color.g = bbox.is_board ? 1.0 : 0.0;
    marker.color.b = 0.0;
    marker.scale.x = 0.05;

    auto to_ros_point = [](const Eigen::Vector3f& eigen_point)
    {
        geometry_msgs::Point ros_p;
        ros_p.x = eigen_point.x();
        ros_p.y = eigen_point.y();
        ros_p.z = eigen_point.z();
        return ros_p;
    };

    marker.points.push_back(to_ros_point(obb_x * -0.5f * bbox.large_side_length +
                                         obb_y * -0.5f * bbox.small_side_length + obb_z * -0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * +0.5f * bbox.large_side_length +
                                         obb_y * -0.5f * bbox.small_side_length + obb_z * -0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * +0.5f * bbox.large_side_length +
                                         obb_y * +0.5f * bbox.small_side_length + obb_z * -0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * -0.5f * bbox.large_side_length +
                                         obb_y * +0.5f * bbox.small_side_length + obb_z * -0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * -0.5f * bbox.large_side_length +
                                         obb_y * -0.5f * bbox.small_side_length + obb_z * -0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * -0.5f * bbox.large_side_length +
                                         obb_y * -0.5f * bbox.small_side_length + obb_z * +0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * +0.5f * bbox.large_side_length +
                                         obb_y * -0.5f * bbox.small_side_length + obb_z * +0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * +0.5f * bbox.large_side_length +
                                         obb_y * -0.5f * bbox.small_side_length + obb_z * -0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * +0.5f * bbox.large_side_length +
                                         obb_y * -0.5f * bbox.small_side_length + obb_z * +0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * +0.5f * bbox.large_side_length +
                                         obb_y * +0.5f * bbox.small_side_length + obb_z * +0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * +0.5f * bbox.large_side_length +
                                         obb_y * +0.5f * bbox.small_side_length + obb_z * -0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * +0.5f * bbox.large_side_length +
                                         obb_y * +0.5f * bbox.small_side_length + obb_z * +0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * -0.5f * bbox.large_side_length +
                                         obb_y * +0.5f * bbox.small_side_length + obb_z * +0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * -0.5f * bbox.large_side_length +
                                         obb_y * +0.5f * bbox.small_side_length + obb_z * -0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * -0.5f * bbox.large_side_length +
                                         obb_y * +0.5f * bbox.small_side_length + obb_z * +0.5f * bbox.depth));
    marker.points.push_back(to_ros_point(obb_x * -0.5f * bbox.large_side_length +
                                         obb_y * -0.5f * bbox.small_side_length + obb_z * +0.5f * bbox.depth));

    pub_debug_marker_.publish(marker);
}

void HolePatternDetectorROS::publishStatus(const std::string& text) noexcept
{
    std_msgs::String status;
    status.data = text;
    pub_status_.publish(status);
}

void HolePatternDetectorROS::publishEmptyDetections(const std_msgs::Header& header) noexcept
{
    sensor_calib_msgs::CartesianPointMeasurements empty_measurements;
    empty_measurements.header = header;
    pub_cartesian_.publish(empty_measurements);
}

void HolePatternDetectorROS::publishResults(const HolePatternDetectorResult& result,
                                            const std_msgs::Header& header) noexcept
{
    sensor_calib_msgs::CartesianPointMeasurements board_measurements;
    board_measurements.header = header;
    for (const auto& p_elem : result.lidar_predicted_holes)
    {
        const Eigen::Vector3d& p = p_elem.second;
        sensor_calib_msgs::CartesianPointMeasurement point_meas;
        point_meas.id = p_elem.first;
        point_meas.point.x = p.x();
        point_meas.point.y = p.y();
        point_meas.point.z = p.z();
        board_measurements.measured_points.push_back(point_meas);
    }
    pub_cartesian_.publish(board_measurements);

    visualization_msgs::Marker marker;
    marker.header = header;
    marker.ns = "reference_points";
    marker.type = visualization_msgs::Marker::SPHERE;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.color.a = 1.0;
    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;

    for (const auto& p_elem : result.lidar_predicted_holes)
    {
        const Eigen::Vector3d& p = p_elem.second;
        marker.id = p_elem.first;
        marker.pose.position.x = p.x();
        marker.pose.position.y = p.y();
        marker.pose.position.z = p.z();
        const double hole_diameter = lidar_reference_points_[p_elem.first].radius * 2;
        marker.scale.x = hole_diameter;
        marker.scale.y = hole_diameter;
        marker.scale.z = hole_diameter;
        pub_marker_.publish(marker);
    }

    geometry_msgs::TransformStamped transform_stamped;
    transform_stamped.header = header;
    transform_stamped.child_frame_id = "hole_board_" + header.frame_id;
    transform_stamped.transform.translation.x = result.translation.x();
    transform_stamped.transform.translation.y = result.translation.y();
    transform_stamped.transform.translation.z = result.translation.z();
    transform_stamped.transform.rotation.x = result.rotation.x();
    transform_stamped.transform.rotation.y = result.rotation.y();
    transform_stamped.transform.rotation.z = result.rotation.z();
    transform_stamped.transform.rotation.w = result.rotation.w();
    transform_broadcaster_.sendTransform(transform_stamped);
}
