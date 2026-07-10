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
#include <optional>
#include <string>

#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <sensor_calib_msgs/msg/cartesian_point_measurements.hpp>

#include "../core/navsat_to_ins_frame.h"

class NavSatToInsFrameROS2 : public rclcpp::Node
{
  public:
    NavSatToInsFrameROS2(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) noexcept;

  private:
    void parseBoardConfig() noexcept;
    void createAntennaSubscribers() noexcept;
    void callbackSensorFix(const sensor_msgs::msg::NavSatFix::SharedPtr msg) noexcept;
    void callbackSensorOrientation(const geometry_msgs::msg::QuaternionStamped::SharedPtr msg) noexcept;
    void callbackBoardFix(const sensor_msgs::msg::NavSatFix::SharedPtr msg, NavSatToInsFrame::ReceiverID antenna_id) noexcept;
    void tryPublishMeasurements() noexcept;

    NavSatToInsFrame core_;

    std::optional<std_msgs::msg::Header> last_fix_header_;
    std::string gnss_measurements_topic_;

    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_fix_;
    rclcpp::Subscription<geometry_msgs::msg::QuaternionStamped>::SharedPtr sub_orientation_;
    std::map<NavSatToInsFrame::ReceiverID, rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr> antenna_subs_;
    rclcpp::Publisher<sensor_calib_msgs::msg::CartesianPointMeasurements>::SharedPtr pub_measurements_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_markers_;
};
