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
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include <sensor_calib_msgs/msg/cartesian_point_measurement.hpp>

#include "navsat_to_local_utm_ros.h"

NavSatToLocalUtmROS2::NavSatToLocalUtmROS2(const rclcpp::NodeOptions& options) noexcept
    : Node("navsat_to_local_utm", options)
{
    gnss_measurements_topic_ =
        declare_parameter<std::string>("gnss_measurements_topic", "/sensor_calib/gnss_measurements");
    frame_id_ = declare_parameter<std::string>("frame_id", "local_utm");
    core_.geoid_height_ = declare_parameter<double>("geoid_height", 0.0);

    pub_measurements_ = create_publisher<sensor_calib_msgs::msg::CartesianPointMeasurements>("~/positions", 1);
    pub_markers_ = create_publisher<visualization_msgs::msg::Marker>("~/antenna_markers", 1);
    pub_origin_ = create_publisher<sensor_calib_msgs::msg::UtmPoint>(
        "~/origin", rclcpp::QoS(1).transient_local());
    static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

    parseBoardConfig();
    createGnssSubscribers();
}

void NavSatToLocalUtmROS2::parseBoardConfig() noexcept
{
    const std::string board_config_file = declare_parameter<std::string>("board_config_file", "");
    if (board_config_file.empty())
    {
        RCLCPP_WARN(get_logger(), "board_config_file is empty; no gnss_antennas loaded");
        return;
    }

    std::vector<ReceiverID> gnss_ids;

    try
    {
        const YAML::Node root = YAML::LoadFile(board_config_file);
        if (root["boards"] && root["boards"].IsSequence())
        {
            for (const auto& board_description : root["boards"])
            {
                if (!board_description["gnss_antennas"] || !board_description["gnss_antennas"].IsSequence())
                    continue;

                for (const auto& antenna : board_description["gnss_antennas"])
                {
                    if (!antenna["id"])
                        continue;

                    const auto gnss_id = static_cast<ReceiverID>(antenna["id"].as<int>());
                    if (std::find(gnss_ids.begin(), gnss_ids.end(), gnss_id) == gnss_ids.end())
                        gnss_ids.push_back(gnss_id);
                }
            }
        }
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(get_logger(), "Failed to parse board_config_file '%s': %s", board_config_file.c_str(), e.what());
        return;
    }

    core_.gnss_ids_ = gnss_ids;

    if (core_.gnss_ids_.empty())
        RCLCPP_WARN(get_logger(),
                    "No gnss_antennas found in board_config. Node will not publish antenna absolute positions.");
}

void NavSatToLocalUtmROS2::createGnssSubscribers() noexcept
{
    for (const ReceiverID gnss_id : core_.gnss_ids_)
    {
        const std::string topic = gnss_measurements_topic_ + "/antenna_" + std::to_string(gnss_id);
        gnss_subs_[gnss_id] = create_subscription<sensor_msgs::msg::NavSatFix>(
            topic,
            rclcpp::SensorDataQoS(),
            [this, gnss_id](const sensor_msgs::msg::NavSatFix::SharedPtr msg)
            { callbackGnssFix(msg, gnss_id); });
        RCLCPP_INFO(get_logger(), "Subscribed GNSS antenna %d on topic %s", gnss_id, topic.c_str());
    }
}

void NavSatToLocalUtmROS2::callbackGnssFix(const sensor_msgs::msg::NavSatFix::SharedPtr msg,
                                            const ReceiverID gnss_id) noexcept
{
    if (!msg)
        return;

    if (msg->status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX)
        return;

    core_.gnss_fixes_[gnss_id] = {msg->latitude, msg->longitude, msg->altitude};

    publishMeasurements(msg->header);
}

void NavSatToLocalUtmROS2::publishMeasurements(const std_msgs::msg::Header& header) noexcept
{
    const std::vector<LocalPoint> points = core_.computeLocalPoints();

    if (!origin_published_ && core_.origin_)
    {
        sensor_calib_msgs::msg::UtmPoint origin_msg;
        origin_msg.header.stamp = header.stamp;
        origin_msg.header.frame_id = frame_id_;
        origin_msg.easting = core_.origin_->x;
        origin_msg.northing = core_.origin_->y;
        origin_msg.altitude = core_.origin_->z;
        origin_msg.zone = core_.origin_->zone;
        origin_msg.north_hemisphere = core_.origin_->north_hemisphere;
        origin_msg.latitude = core_.origin_fix_->latitude;
        origin_msg.longitude = core_.origin_fix_->longitude;
        pub_origin_->publish(origin_msg);
        origin_published_ = true;
        RCLCPP_INFO(get_logger(),
                    "UTM origin frozen at E=%.3f N=%.3f alt=%.3f zone=%d%s",
                    core_.origin_->x,
                    core_.origin_->y,
                    core_.origin_->z,
                    core_.origin_->zone,
                    core_.origin_->north_hemisphere ? "N" : "S");

        if (frame_id_ != "utm")
        {
            geometry_msgs::msg::TransformStamped anchor;
            anchor.header.stamp = header.stamp;
            anchor.header.frame_id = "utm";
            anchor.child_frame_id = frame_id_;
            anchor.transform.translation.x = core_.origin_->x;
            anchor.transform.translation.y = core_.origin_->y;
            anchor.transform.translation.z = core_.origin_->z;
            anchor.transform.rotation.w = 1.0;
            static_tf_broadcaster_->sendTransform(anchor);
            RCLCPP_INFO(get_logger(), "Broadcasting static tf utm -> %s (absolute anchor)", frame_id_.c_str());
        }
        else
        {
            RCLCPP_INFO(get_logger(), "frame_id is 'utm', not broadcasting an absolute anchor tf");
        }
    }

    sensor_calib_msgs::msg::CartesianPointMeasurements out_msg;
    out_msg.header.stamp = header.stamp;
    out_msg.header.frame_id = frame_id_;

    visualization_msgs::msg::Marker marker;
    marker.header = out_msg.header;
    marker.ns = "gnss_antennas_" + out_msg.header.frame_id;
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.15;
    marker.scale.y = 0.15;
    marker.scale.z = 0.15;
    marker.color.a = 1;
    marker.color.r = 1;
    marker.color.g = 0;
    marker.color.b = 0;

    for (const LocalPoint& point : points)
    {
        sensor_calib_msgs::msg::CartesianPointMeasurement meas;
        meas.id = point.id;
        meas.point.x = point.x;
        meas.point.y = point.y;
        meas.point.z = point.z;
        out_msg.measured_points.push_back(meas);

        marker.points.push_back(meas.point);
    }

    pub_measurements_->publish(out_msg);
    pub_markers_->publish(marker);
}
