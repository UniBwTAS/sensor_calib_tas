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

#include <array>
#include <string>

#include <vehicle_msgs/msg/measurement_availability.hpp>
#include <vehicle_msgs/msg/wheel_speed_state.hpp>
#include <vehicle_msgs/utils.hpp>

#include "standstill_orientation_freezer_ros.h"

StandstillOrientationFreezerROS2::StandstillOrientationFreezerROS2(const rclcpp::NodeOptions& options) noexcept
    : Node("standstill_orientation_freezer", options)
{
    const std::string odom_topic = declare_parameter<std::string>("odom_topic", "/sensor/ins/oxts_rt3000/gps/odom");
    const std::string feedback_topic = declare_parameter<std::string>("feedback_topic", "/actuator/vehicle/feedback");
    const std::string output_topic =
        declare_parameter<std::string>("output_topic", "/localization/oxts_rt3000/standstill_orientation");
    const std::string output_odom_topic =
        declare_parameter<std::string>("output_odom_topic", "/localization/oxts_rt3000/standstill_odometry");

    pub_stabilized_orientation_ = create_publisher<geometry_msgs::msg::QuaternionStamped>(output_topic, 1);
    pub_stabilized_odometry_ = create_publisher<nav_msgs::msg::Odometry>(output_odom_topic, 1);

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, 20, [this](const nav_msgs::msg::Odometry::SharedPtr msg) { callbackOdom(msg); });
    sub_feedback_ = create_subscription<vehicle_msgs::msg::Feedback>(
        feedback_topic, 100, [this](const vehicle_msgs::msg::Feedback::SharedPtr msg) { callbackFeedback(msg); });
}

void StandstillOrientationFreezerROS2::callbackOdom(const nav_msgs::msg::Odometry::SharedPtr msg) noexcept
{
    if (!msg)
        return;

    const auto& q = msg->pose.pose.orientation;
    const StandstillOrientationFreezer::Quaternion stabilized = core_.stabilize({q.x, q.y, q.z, q.w});

    geometry_msgs::msg::QuaternionStamped orientation;
    orientation.header = msg->header;
    orientation.quaternion.x = stabilized.x;
    orientation.quaternion.y = stabilized.y;
    orientation.quaternion.z = stabilized.z;
    orientation.quaternion.w = stabilized.w;

    if (core_.vehicleIsStatic())
    {
        if (!frozen_odometry_)
            frozen_odometry_ = *msg;

        nav_msgs::msg::Odometry odom = *frozen_odometry_;
        odom.header.stamp = msg->header.stamp;
        pub_stabilized_odometry_->publish(odom);
    }
    else
    {
        frozen_odometry_ = *msg;
        pub_stabilized_odometry_->publish(*msg);
    }

    pub_stabilized_orientation_->publish(orientation);
}

void StandstillOrientationFreezerROS2::callbackFeedback(const vehicle_msgs::msg::Feedback::SharedPtr msg) noexcept
{
    if (!msg)
        return;

    if (msg->onboard_yaw_rate_esp.availability.data < vehicle_msgs::msg::MeasurementAvailability::MEAN)
    {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Gyro measurement not available in Feedback message");
        return;
    }

    std::array<vehicle_msgs::msg::WheelSpeedState, 4> wheel_speed_states;
    vehicle_msgs::four_wheels::getWheels(
        msg->wheel_speed, wheel_speed_states[0], wheel_speed_states[1], wheel_speed_states[2], wheel_speed_states[3]);

    if (!vehicle_msgs::four_wheels::allSpeedsAvailable(
            wheel_speed_states[0], wheel_speed_states[1], wheel_speed_states[2], wheel_speed_states[3]))
    {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Feedback message lacks speed measurement");
        return;
    }

    const std::array<double, 4> wheel_speeds{wheel_speed_states[0].speed.mean,
                                             wheel_speed_states[1].speed.mean,
                                             wheel_speed_states[2].speed.mean,
                                             wheel_speed_states[3].speed.mean};

    core_.setVehicleStatic(StandstillOrientationFreezer::isStatic(wheel_speeds, msg->onboard_yaw_rate_esp.mean));
}
