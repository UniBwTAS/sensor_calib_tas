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
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <sensor_calib_msgs/msg/cartesian_point_measurements.hpp>
#include <sensor_calib_msgs/msg/utm_point.hpp>

#include "../core/navsat_to_local_utm.h"

class NavSatToLocalUtmROS2 : public rclcpp::Node
{
  public:
    NavSatToLocalUtmROS2(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) noexcept;

  private:
    void parseBoardConfig() noexcept;
    void createGnssSubscribers() noexcept;
    void callbackGnssFix(const sensor_msgs::msg::NavSatFix::SharedPtr msg, ReceiverID gnss_id) noexcept;
    void publishMeasurements(const std_msgs::msg::Header& header) noexcept;

    NavSatToLocalUtm core_;

    std::string gnss_measurements_topic_;
    std::string frame_id_;
    bool origin_published_{false};

    std::map<ReceiverID, rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr> gnss_subs_;
    rclcpp::Publisher<sensor_calib_msgs::msg::CartesianPointMeasurements>::SharedPtr pub_measurements_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_markers_;
    rclcpp::Publisher<sensor_calib_msgs::msg::UtmPoint>::SharedPtr pub_origin_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
};
