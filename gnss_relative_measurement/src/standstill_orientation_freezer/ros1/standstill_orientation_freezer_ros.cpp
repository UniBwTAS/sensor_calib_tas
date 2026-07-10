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

#include <geometry_msgs/QuaternionStamped.h>

#include <vehicle_msgs/WheelId.h>
#include <vehicle_msgs/utils.h>

#include "standstill_orientation_freezer_ros.h"

StandstillOrientationFreezerROS1::StandstillOrientationFreezerROS1(ros::NodeHandle& nh) noexcept : nh_(nh)
{
    std::string odom_topic, feedback_topic, output_topic, output_odom_topic;

    nh_.param("odom_topic", odom_topic, std::string("/sensor/ins/oxts_rt3000/gps/odom"));
    nh_.param("feedback_topic", feedback_topic, std::string("/actuator/vehicle/feedback"));
    nh_.param("output_topic", output_topic, std::string("/localization/oxts_rt3000/standstill_orientation"));
    nh_.param("output_odom_topic", output_odom_topic, std::string("/localization/oxts_rt3000/standstill_odometry"));

    sub_odom_ =
        nh_.subscribe<nav_msgs::Odometry>(odom_topic, 20, &StandstillOrientationFreezerROS1::callbackOdom, this);
    const ros::TransportHints transport_hints = ros::TransportHints().tcp().tcpNoDelay(true);
    sub_feedback_ =
        nh_.subscribe(feedback_topic, 100, &StandstillOrientationFreezerROS1::callbackFeedback, this, transport_hints);

    pub_stabilized_orientation_ = nh_.advertise<geometry_msgs::QuaternionStamped>(output_topic, 1);
    pub_stabilized_odometry_ = nh_.advertise<nav_msgs::Odometry>(output_odom_topic, 1);
}

void StandstillOrientationFreezerROS1::callbackOdom(const nav_msgs::Odometry::ConstPtr& msg) noexcept
{
    if (!msg)
        return;

    const auto& q = msg->pose.pose.orientation;
    const StandstillOrientationFreezer::Quaternion stabilized = core_.stabilize({q.x, q.y, q.z, q.w});

    geometry_msgs::QuaternionStamped orientation;
    orientation.header = msg->header;
    orientation.quaternion.x = stabilized.x;
    orientation.quaternion.y = stabilized.y;
    orientation.quaternion.z = stabilized.z;
    orientation.quaternion.w = stabilized.w;

    if (core_.vehicleIsStatic())
    {
        if (!frozen_odometry_)
            frozen_odometry_ = *msg;

        nav_msgs::Odometry odom = *frozen_odometry_;
        odom.header.stamp = msg->header.stamp;
        pub_stabilized_odometry_.publish(odom);
    }
    else
    {
        frozen_odometry_ = *msg;
        pub_stabilized_odometry_.publish(*msg);
    }

    pub_stabilized_orientation_.publish(orientation);
}

void StandstillOrientationFreezerROS1::callbackFeedback(const vehicle_msgs::Feedback::ConstPtr& msg) noexcept
{
    if (!msg)
        return;

    if (msg->onboard_yaw_rate_esp.availability.data < vehicle_msgs::MeasurementAvailability::MEAN)
    {
        ROS_ERROR_THROTTLE(1, "Gyro measurement not available in Feedback message");
        return;
    }

    std::array<vehicle_msgs::WheelSpeedState, 4> wheel_speed_states;
    vehicle_msgs::four_wheels::getWheels(
        msg->wheel_speed, wheel_speed_states[0], wheel_speed_states[1], wheel_speed_states[2], wheel_speed_states[3]);

    if (!vehicle_msgs::four_wheels::allSpeedsAvailable(
            wheel_speed_states[0], wheel_speed_states[1], wheel_speed_states[2], wheel_speed_states[3]))
    {
        ROS_ERROR_THROTTLE(1, "Feedback message lacks speed measurement");
        return;
    }

    const std::array<double, 4> wheel_speeds{wheel_speed_states[0].speed.mean,
                                             wheel_speed_states[1].speed.mean,
                                             wheel_speed_states[2].speed.mean,
                                             wheel_speed_states[3].speed.mean};

    core_.setVehicleStatic(StandstillOrientationFreezer::isStatic(wheel_speeds, msg->onboard_yaw_rate_esp.mean));
}
