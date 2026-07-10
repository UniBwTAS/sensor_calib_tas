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

#include <optional>

#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <vehicle_msgs/msg/feedback.hpp>

#include "../core/standstill_orientation_freezer.h"

class StandstillOrientationFreezerROS2 : public rclcpp::Node
{
  public:
    StandstillOrientationFreezerROS2(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) noexcept;

  private:
    void callbackOdom(const nav_msgs::msg::Odometry::SharedPtr msg) noexcept;
    void callbackFeedback(const vehicle_msgs::msg::Feedback::SharedPtr msg) noexcept;

    StandstillOrientationFreezer core_;

    std::optional<nav_msgs::msg::Odometry> frozen_odometry_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Subscription<vehicle_msgs::msg::Feedback>::SharedPtr sub_feedback_;
    rclcpp::Publisher<geometry_msgs::msg::QuaternionStamped>::SharedPtr pub_stabilized_orientation_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_stabilized_odometry_;
};
