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

#include <algorithm>
#include <functional>
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>
#include <Eigen/Geometry>

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <sensor_calib_msgs/msg/cartesian_point_measurement.hpp>

#include "hole_pattern_detector_ros.h"

HolePatternDetectorROS2::HolePatternDetectorROS2(const rclcpp::NodeOptions& options)
    : Node("hole_pattern_detector", options)
{
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    transform_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    parseBoardConfig();

    const HolePatternDetectorCoreConfig defaults;
    declare_parameter<double>("plane_distance_threshold", defaults.plane_distance_threshold);
    declare_parameter<int>("max_angle_to_upright", defaults.max_angle_to_upright);
    declare_parameter<double>("cluster_tolerance", defaults.cluster_tolerance);
    declare_parameter<int>("min_num_points_on_board", defaults.min_num_points_on_board);
    declare_parameter<int>("max_num_points_on_board", defaults.max_num_points_on_board);
    declare_parameter<double>("depth_tolerance", defaults.depth_tolerance);
    declare_parameter<double>("width_tolerance", defaults.width_tolerance);
    declare_parameter<double>("height_tolerance", defaults.height_tolerance);
    declare_parameter<int>("normal_tolerance", defaults.normal_tolerance);
    declare_parameter<double>("min_distance_between_edge_points", defaults.min_distance_between_edge_points);
    declare_parameter<double>("max_distance_between_edge_points", defaults.max_distance_between_edge_points);
    declare_parameter<double>("r_limit", defaults.r_limit);
    declare_parameter<int>("max_num_input_points", 0);  // 0 = guard disabled
    declare_parameter<bool>("crop_in_base_link", false);
    declare_parameter<double>("min_x", -1000.0);
    declare_parameter<double>("max_x", 1000.0);
    declare_parameter<double>("min_y", -1000.0);
    declare_parameter<double>("max_y", 1000.0);
    declare_parameter<double>("min_z", -1000.0);
    declare_parameter<double>("max_z", 1000.0);
    declare_parameter<bool>("auto_crop_from_gnss", false);
    declare_parameter<double>("auto_crop_window_xy", 5.0);
    declare_parameter<double>("auto_crop_window_z", 1.0);
    reconfigure({});

    param_cb_ =
        add_on_set_parameters_callback(std::bind(&HolePatternDetectorROS2::reconfigure, this, std::placeholders::_1));

    pub_cartesian_ = create_publisher<sensor_calib_msgs::msg::CartesianPointMeasurements>("~/detections", 1);
    pub_status_ = create_publisher<std_msgs::msg::String>("~/detection_status", 1);
    pub_marker_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/detection_markers_array", 1);
    pub_edge_points_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/edge_points", 1);
    pub_board_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/segmented_board", 1);
    pub_filtered_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/pointcloud_xyz_filtered", 1);
    pub_debug_marker_ = create_publisher<visualization_msgs::msg::Marker>("~/debug_markers", 1);

    point_cloud_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions point_cloud_options;
    point_cloud_options.callback_group = point_cloud_cb_group_;
    point_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "point_cloud", 1, [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { callbackPointCloud(msg); },
        point_cloud_options);

    gnss_measurements_sub_ = create_subscription<sensor_calib_msgs::msg::CartesianPointMeasurements>(
        "gnss_measurements",
        1,
        [this](const sensor_calib_msgs::msg::CartesianPointMeasurements::SharedPtr msg)
        { callbackGnssMeasurements(msg); });
}

void HolePatternDetectorROS2::parseBoardConfig() noexcept
{
    double board_width = 0.0;
    double board_height = 0.0;
    const std::string board_config_file = declare_parameter<std::string>("board_config_file", "");
    if (board_config_file.empty())
    {
        RCLCPP_FATAL(get_logger(), "board_config_file is empty");
        throw std::runtime_error("board_config_file is empty");
    }

    YAML::Node root = YAML::LoadFile(board_config_file);
    if (!root["boards"] || !root["boards"].IsSequence())
    {
        RCLCPP_FATAL(get_logger(), "board_config file must contain a 'boards' sequence");
        throw std::runtime_error("invalid board_config yaml");
    }

    for (const auto& board_description : root["boards"])
    {
        if (board_description["gnss_antennas"] && board_description["gnss_antennas"].IsSequence())
        {
            for (const auto& gnss_antenna : board_description["gnss_antennas"])
            {
                if (!gnss_antenna["id"])
                    continue;
                const int id = gnss_antenna["id"].as<int>();
                gnss_antennas_board_[id] = Eigen::Vector3d(gnss_antenna["x"] ? gnss_antenna["x"].as<double>() : 0.0,
                                                           gnss_antenna["y"] ? gnss_antenna["y"].as<double>() : 0.0,
                                                           gnss_antenna["z"] ? gnss_antenna["z"].as<double>() : 0.0);
            }
        }

        if (!board_description["lidar_reference_points"] || !board_description["lidar_reference_points"].IsSequence())
            continue;

        for (const auto& lidar_reference_point : board_description["lidar_reference_points"])
        {
            if (!lidar_reference_point["id"])
                continue;
            const int id = lidar_reference_point["id"].as<int>();
            lidar_reference_points_[id].position.x() =
                lidar_reference_point["x"] ? lidar_reference_point["x"].as<double>() : 0.0;
            lidar_reference_points_[id].position.y() =
                lidar_reference_point["y"] ? lidar_reference_point["y"].as<double>() : 0.0;
            lidar_reference_points_[id].position.z() =
                lidar_reference_point["z"] ? lidar_reference_point["z"].as<double>() : 0.0;
            const double size = lidar_reference_point["size"] ? lidar_reference_point["size"].as<double>() : 0.24;
            lidar_reference_points_[id].radius = size / 2.0;
        }

        board_width = board_description["width"] ? board_description["width"].as<double>() : 0.0;
        board_height = board_description["height"] ? board_description["height"].as<double>() : 0.0;
    }
    core_.setBoardConfig(lidar_reference_points_, board_width, board_height);
}

rcl_interfaces::msg::SetParametersResult
HolePatternDetectorROS2::reconfigure(const std::vector<rclcpp::Parameter>& /*parameters*/) noexcept
{
    HolePatternDetectorCoreConfig config;
    config.plane_distance_threshold = get_parameter("plane_distance_threshold").as_double();
    config.max_angle_to_upright = static_cast<int>(get_parameter("max_angle_to_upright").as_int());
    config.cluster_tolerance = get_parameter("cluster_tolerance").as_double();
    config.min_num_points_on_board = static_cast<int>(get_parameter("min_num_points_on_board").as_int());
    config.max_num_points_on_board = static_cast<int>(get_parameter("max_num_points_on_board").as_int());
    config.depth_tolerance = get_parameter("depth_tolerance").as_double();
    config.width_tolerance = get_parameter("width_tolerance").as_double();
    config.height_tolerance = get_parameter("height_tolerance").as_double();
    config.normal_tolerance = static_cast<int>(get_parameter("normal_tolerance").as_int());
    config.min_distance_between_edge_points = get_parameter("min_distance_between_edge_points").as_double();
    config.max_distance_between_edge_points = get_parameter("max_distance_between_edge_points").as_double();
    config.r_limit = get_parameter("r_limit").as_double();
    core_.setConfig(config);
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    return result;
}

void HolePatternDetectorROS2::callbackPointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    if (!lidar_from_base_link_valid_ && !getLiDARPoseFromTF(msg->header.frame_id))
        return;

    auto pcl_cloud = fromPointCloud2(msg);

    const bool auto_crop_active = get_parameter("auto_crop_from_gnss").as_bool() && autoCropCenter().has_value();
    const std::string status_suffix = auto_crop_active ? " [auto crop]" : "";

    cropPointCloud(pcl_cloud);

    pub_filtered_cloud_->publish(toPointCloud2(*pcl_cloud, msg->header));


    const auto max_num_input_points =
        static_cast<std::size_t>(std::max<int64_t>(0, get_parameter("max_num_input_points").as_int()));
    if (max_num_input_points > 0 && pcl_cloud->size() > max_num_input_points)
    {
        RCLCPP_WARN_THROTTLE(get_logger(),
                             *get_clock(),
                             5000,
                             "Crop box too wide for board detection (%zu points > %zu), narrow the crop",
                             pcl_cloud->size(),
                             max_num_input_points);
        publishStatus("crop too wide: " + std::to_string(pcl_cloud->size()) + " points > " +
                      std::to_string(max_num_input_points) + ", detection skipped" + status_suffix);
        publishEmptyDetections(msg->header);
        return;
    }

    const HolePatternDetectorResult result = core_.process(pcl_cloud, lidar_from_base_link_);

    visualization_msgs::msg::Marker delete_marker;
    delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    pub_debug_marker_->publish(delete_marker);
    const bool any_board = std::any_of(
        result.bounding_boxes.begin(), result.bounding_boxes.end(), [](const BoundingBox& b) { return b.is_board; });
    int bbox_id = 0;
    for (const auto& bbox : result.bounding_boxes)
    {
        if (!any_board || bbox.is_board)
            visualizeClusterBoundingBox(bbox, msg->header, bbox_id);
        ++bbox_id;
    }

    if (!result.success)
    {
        publishStatus("no board: " + std::to_string(pcl_cloud->size()) + " points, " +
                      std::to_string(result.bounding_boxes.size()) + " clusters" + status_suffix);
        publishEmptyDetections(msg->header);
        return;
    }

    publishStatus("board detected: " + std::to_string(result.board_cloud.size()) + " points on board" + status_suffix);
    pub_board_->publish(toPointCloud2(result.board_cloud, msg->header));
    pub_edge_points_->publish(toPointCloud2(result.edge_points, msg->header));
    publishResults(result, msg->header);
}

bool HolePatternDetectorROS2::getLiDARPoseFromTF(const std::string& frame_id) noexcept
{
    try
    {
        const auto tf_msg = tf_buffer_->lookupTransform(frame_id, "base_link", tf2::TimePointZero);
        const auto& t = tf_msg.transform.translation;
        const auto& q = tf_msg.transform.rotation;
        lidar_from_base_link_ =
            Eigen::Translation3d(t.x, t.y, t.z) * Eigen::Isometry3d(Eigen::Quaterniond(q.w, q.x, q.y, q.z));
        lidar_from_base_link_valid_ = true;
        return true;
    }
    catch (const std::exception&)
    {
        RCLCPP_WARN(get_logger(), "Could not get tf from base_link to %s", frame_id.c_str());
        return false;
    }
}

void HolePatternDetectorROS2::visualizeClusterBoundingBox(const BoundingBox& bbox,
                                                          const std_msgs::msg::Header& header,
                                                          int id) noexcept
{
    const Eigen::Vector3f obb_x = bbox.rotation.col(0);
    const Eigen::Vector3f obb_y = bbox.rotation.col(1);
    const Eigen::Vector3f obb_z = bbox.rotation.col(2);
    visualization_msgs::msg::Marker marker;
    marker.header = header;
    marker.ns = bbox.is_board ? "board" : "candidates";
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = bbox.position.x();
    marker.pose.position.y = bbox.position.y();
    marker.pose.position.z = bbox.position.z();
    marker.pose.orientation.w = 1.0;
    marker.color.a = 1.0;
    marker.color.r = bbox.is_board ? 0.0 : 1.0;
    marker.color.g = bbox.is_board ? 1.0 : 0.0;
    marker.color.b = 0.0;
    marker.scale.x = 0.05;

    auto to_ros_point = [](const Eigen::Vector3f eigen_point)
    {
        geometry_msgs::msg::Point ros_p;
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

    pub_debug_marker_->publish(marker);
}

void HolePatternDetectorROS2::publishStatus(const std::string& text) noexcept
{
    std_msgs::msg::String status;
    status.data = text;
    pub_status_->publish(status);
}

void HolePatternDetectorROS2::publishEmptyDetections(const std_msgs::msg::Header& header) noexcept
{
    sensor_calib_msgs::msg::CartesianPointMeasurements empty_measurements;
    empty_measurements.header = header;
    pub_cartesian_->publish(empty_measurements);
}

void HolePatternDetectorROS2::publishResults(const HolePatternDetectorResult& result,
                                             const std_msgs::msg::Header& header) noexcept
{
    sensor_calib_msgs::msg::CartesianPointMeasurements board_measurements;
    board_measurements.header = header;
    for (const auto& p_elem : result.lidar_predicted_holes)
    {
        sensor_calib_msgs::msg::CartesianPointMeasurement point_meas;
        point_meas.id = p_elem.first;
        point_meas.point.x = p_elem.second.x();
        point_meas.point.y = p_elem.second.y();
        point_meas.point.z = p_elem.second.z();
        board_measurements.measured_points.push_back(point_meas);
    }
    pub_cartesian_->publish(board_measurements);

    visualization_msgs::msg::MarkerArray marker_array;
    visualization_msgs::msg::Marker marker;
    marker.header = header;
    marker.ns = "reference_points";
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.color.a = 1.0;
    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;

    for (const auto& p_elem : result.lidar_predicted_holes)
    {
        marker.id = p_elem.first;
        marker.pose.position.x = p_elem.second.x();
        marker.pose.position.y = p_elem.second.y();
        marker.pose.position.z = p_elem.second.z();
        const double hole_diameter = lidar_reference_points_[p_elem.first].radius * 2;
        marker.scale.x = hole_diameter;
        marker.scale.y = hole_diameter;
        marker.scale.z = hole_diameter;
        marker_array.markers.push_back(marker);
    }
    pub_marker_->publish(marker_array);

    geometry_msgs::msg::TransformStamped transform_stamped;
    transform_stamped.header = header;
    transform_stamped.child_frame_id = "hole_board_" + header.frame_id;
    transform_stamped.transform.translation.x = result.translation.x();
    transform_stamped.transform.translation.y = result.translation.y();
    transform_stamped.transform.translation.z = result.translation.z();
    transform_stamped.transform.rotation.x = result.rotation.x();
    transform_stamped.transform.rotation.y = result.rotation.y();
    transform_stamped.transform.rotation.z = result.rotation.z();
    transform_stamped.transform.rotation.w = result.rotation.w();
    transform_broadcaster_->sendTransform(transform_stamped);
}

void HolePatternDetectorROS2::callbackGnssMeasurements(
    const sensor_calib_msgs::msg::CartesianPointMeasurements::SharedPtr msg) noexcept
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
        const auto tf_msg = tf_buffer_->lookupTransform(
            "base_link", msg->header.frame_id, tf2::TimePointZero, tf2::durationFromSec(0.1));
        const auto& t = tf_msg.transform.translation;
        const auto& q = tf_msg.transform.rotation;
        const Eigen::Isometry3d base_link_from_measurement =
            Eigen::Translation3d(t.x, t.y, t.z) * Eigen::Isometry3d(Eigen::Quaterniond(q.w, q.x, q.y, q.z));
        const std::lock_guard<std::mutex> lock(board_center_mutex_);
        board_center_base_link_ = base_link_from_measurement * center;
        board_center_stamp_ = msg->header.stamp;
    }
    catch (const std::exception& e)
    {
        RCLCPP_WARN_THROTTLE(get_logger(),
                             *get_clock(),
                             5000,
                             "Auto crop: no tf base_link->%s: %s",
                             msg->header.frame_id.c_str(),
                             e.what());
    }
}

std::optional<Eigen::Vector3d> HolePatternDetectorROS2::autoCropCenter() noexcept
{
    const std::lock_guard<std::mutex> lock(board_center_mutex_);
    if (!board_center_base_link_)
    {
        return std::nullopt;
    }
    if (get_clock()->now() - board_center_stamp_ > rclcpp::Duration::from_seconds(30.0))
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000, "Auto crop: GNSS board position is stale, using the manual crop box");
        return std::nullopt;
    }
    return board_center_base_link_;
}

void HolePatternDetectorROS2::cropPointCloud(pcl::PointCloud<pcl::PointXYZR>::Ptr& cloud) noexcept
{
    const std::optional<Eigen::Vector3d> auto_center =
        get_parameter("auto_crop_from_gnss").as_bool() ? autoCropCenter() : std::nullopt;
    const bool crop_in_base_link =
        (auto_center.has_value() || get_parameter("crop_in_base_link").as_bool()) && lidar_from_base_link_valid_;
    const Eigen::Isometry3f base_link_from_lidar =
        crop_in_base_link ? lidar_from_base_link_.inverse().cast<float>() : Eigen::Isometry3f::Identity();
    double min_x = get_parameter("min_x").as_double();
    double max_x = get_parameter("max_x").as_double();
    double min_y = get_parameter("min_y").as_double();
    double max_y = get_parameter("max_y").as_double();
    double min_z = get_parameter("min_z").as_double();
    double max_z = get_parameter("max_z").as_double();
    if (auto_center && crop_in_base_link)
    {
        const double window_xy = get_parameter("auto_crop_window_xy").as_double();
        const double window_z = get_parameter("auto_crop_window_z").as_double();
        min_x = auto_center->x() - window_xy;
        max_x = auto_center->x() + window_xy;
        min_y = auto_center->y() - window_xy;
        max_y = auto_center->y() + window_xy;
        min_z = auto_center->z() - window_z;
        max_z = auto_center->z() + window_z;
    }
    pcl::PointCloud<pcl::PointXYZR>::Ptr cropped(new pcl::PointCloud<pcl::PointXYZR>);
    cropped->reserve(cloud->size());
    for (const auto& p : *cloud)
    {
        if (p.x == 0.0f && p.y == 0.0f && p.z == 0.0f)
            continue;  // no-return points (the Hesai driver emits them as zeros)
        const Eigen::Vector3f q = base_link_from_lidar * Eigen::Vector3f(p.x, p.y, p.z);
        if (q.x() >= min_x && q.x() <= max_x && q.y() >= min_y && q.y() <= max_y && q.z() >= min_z &&
            q.z() <= max_z)
            cropped->push_back(p);
    }
    cloud = cropped;
}

pcl::PointCloud<pcl::PointXYZR>::Ptr
HolePatternDetectorROS2::fromPointCloud2(const sensor_msgs::msg::PointCloud2::SharedPtr msg) const noexcept
{
    pcl::PointCloud<pcl::PointXYZR>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZR>);
    cloud->reserve(msg->width * msg->height);

    bool has_ring = false;
    for (const auto& field : msg->fields)
    {
        if (field.name == "ring")
        {
            has_ring = true;
            break;
        }
    }

    sensor_msgs::PointCloud2ConstIterator<float> x_iter(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y_iter(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z_iter(*msg, "z");
    std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<uint16_t>> ring_iter;
    if (has_ring)
        ring_iter.reset(new sensor_msgs::PointCloud2ConstIterator<uint16_t>(*msg, "ring"));

    const std::size_t n = msg->width * msg->height;
    for (std::size_t i = 0; i < n; ++i, ++x_iter, ++y_iter, ++z_iter)
    {
        pcl::PointXYZR p;
        p.x = *x_iter;
        p.y = *y_iter;
        p.z = *z_iter;
        p.ring = ring_iter ? **ring_iter : 0;
        if (ring_iter)
            ++(*ring_iter);
        cloud->push_back(p);
    }
    return cloud;
}

sensor_msgs::msg::PointCloud2 HolePatternDetectorROS2::toPointCloud2(const pcl::PointCloud<pcl::PointXYZR>& cloud,
                                                                     const std_msgs::msg::Header& header) const
{
    sensor_msgs::msg::PointCloud2 msg;
    msg.header = header;
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2Fields(4,
                                  "x",
                                  1,
                                  sensor_msgs::msg::PointField::FLOAT32,
                                  "y",
                                  1,
                                  sensor_msgs::msg::PointField::FLOAT32,
                                  "z",
                                  1,
                                  sensor_msgs::msg::PointField::FLOAT32,
                                  "ring",
                                  1,
                                  sensor_msgs::msg::PointField::UINT16);
    modifier.resize(cloud.size());

    sensor_msgs::PointCloud2Iterator<float> x_iter(msg, "x");
    sensor_msgs::PointCloud2Iterator<float> y_iter(msg, "y");
    sensor_msgs::PointCloud2Iterator<float> z_iter(msg, "z");
    sensor_msgs::PointCloud2Iterator<uint16_t> ring_iter(msg, "ring");
    for (const auto& p : cloud)
    {
        *x_iter = p.x;
        *y_iter = p.y;
        *z_iter = p.z;
        *ring_iter = p.ring;
        ++x_iter;
        ++y_iter;
        ++z_iter;
        ++ring_iter;
    }
    return msg;
}
