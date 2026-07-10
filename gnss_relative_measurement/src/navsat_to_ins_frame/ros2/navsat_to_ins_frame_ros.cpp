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

#include "navsat_to_ins_frame_ros.h"

NavSatToInsFrameROS2::NavSatToInsFrameROS2(const rclcpp::NodeOptions& options) noexcept
    : Node("navsat_to_ins_frame", options)
{
    const std::string fix_topic = declare_parameter<std::string>("fix_topic", "/sensor/ins/oxts_rt3000/gps");
    const std::string orientation_topic =
        declare_parameter<std::string>("orientation_topic", "/localization/oxts/standstill_orientation");
    gnss_measurements_topic_ =
        declare_parameter<std::string>("gnss_measurements_topic", "/sensor_calib/gnss_measurements");

    pub_measurements_ = create_publisher<sensor_calib_msgs::msg::CartesianPointMeasurements>("~/positions", 1);
    pub_markers_ = create_publisher<visualization_msgs::msg::Marker>("~/antenna_markers", 1);

    sub_fix_ = create_subscription<sensor_msgs::msg::NavSatFix>(
        fix_topic, 1, [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) { callbackSensorFix(msg); });
    sub_orientation_ = create_subscription<geometry_msgs::msg::QuaternionStamped>(
        orientation_topic,
        1,
        [this](const geometry_msgs::msg::QuaternionStamped::SharedPtr msg) { callbackSensorOrientation(msg); });

    parseBoardConfig();
    createAntennaSubscribers();
}

void NavSatToInsFrameROS2::parseBoardConfig() noexcept
{
    const std::string board_config_file = declare_parameter<std::string>("board_config_file", "");
    if (board_config_file.empty())
    {
        RCLCPP_WARN(get_logger(), "board_config_file is empty; no gnss_antennas loaded");
        return;
    }

    std::vector<NavSatToInsFrame::ReceiverID> antenna_ids;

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

                    const auto antenna_id = static_cast<NavSatToInsFrame::ReceiverID>(antenna["id"].as<int>());
                    if (std::find(antenna_ids.begin(), antenna_ids.end(), antenna_id) == antenna_ids.end())
                        antenna_ids.push_back(antenna_id);
                }
            }
        }
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(get_logger(), "Failed to parse board_config_file '%s': %s", board_config_file.c_str(), e.what());
        return;
    }

    core_.setAntennaIds(antenna_ids);

    if (!core_.hasAntennas())
        RCLCPP_WARN(get_logger(),
                    "No gnss_antennas found in board_config. Node will not publish antenna relative positions.");
}

void NavSatToInsFrameROS2::createAntennaSubscribers() noexcept
{
    for (const NavSatToInsFrame::ReceiverID antenna_id : core_.antennaIds())
    {
        const std::string topic = gnss_measurements_topic_ + "/antenna_" + std::to_string(antenna_id);
        antenna_subs_[antenna_id] = create_subscription<sensor_msgs::msg::NavSatFix>(
            topic,
            rclcpp::SensorDataQoS(),
            [this, antenna_id](const sensor_msgs::msg::NavSatFix::SharedPtr msg)
            { callbackBoardFix(msg, antenna_id); });
        RCLCPP_INFO(get_logger(), "Subscribed GNSS antenna %d on topic %s", antenna_id, topic.c_str());
    }
}

void NavSatToInsFrameROS2::callbackSensorFix(const sensor_msgs::msg::NavSatFix::SharedPtr msg) noexcept
{
    if (msg->status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX)
        return;

    last_fix_header_ = msg->header;
    core_.setSensorFix({msg->latitude, msg->longitude, msg->altitude});

    tryPublishMeasurements();
}

void NavSatToInsFrameROS2::callbackSensorOrientation(const geometry_msgs::msg::QuaternionStamped::SharedPtr msg) noexcept
{
    const auto& q = msg->quaternion;
    core_.setSensorOrientation(q.x, q.y, q.z, q.w);

    tryPublishMeasurements();
}

void NavSatToInsFrameROS2::callbackBoardFix(const sensor_msgs::msg::NavSatFix::SharedPtr msg,
                                            const NavSatToInsFrame::ReceiverID antenna_id) noexcept
{
    if (!msg)
        return;

    if (msg->status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX)
        return;

    core_.setAntennaFix(antenna_id, {msg->latitude, msg->longitude, msg->altitude});

    tryPublishMeasurements();
}

void NavSatToInsFrameROS2::tryPublishMeasurements() noexcept
{
    if (!core_.ready() || !last_fix_header_)
        return;

    const std::vector<NavSatToInsFrame::RelativePoint> points = core_.computeRelativePoints();

    sensor_calib_msgs::msg::CartesianPointMeasurements out_msg;
    out_msg.header = *last_fix_header_;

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

    for (const NavSatToInsFrame::RelativePoint& point : points)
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
