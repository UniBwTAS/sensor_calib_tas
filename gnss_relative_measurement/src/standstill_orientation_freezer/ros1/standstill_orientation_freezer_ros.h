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

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <vehicle_msgs/Feedback.h>

#include "standstill_orientation_freezer.h"

class StandstillOrientationFreezerROS1
{
  public:
    StandstillOrientationFreezerROS1(ros::NodeHandle& nh) noexcept;

    void callbackOdom(const nav_msgs::Odometry::ConstPtr& msg) noexcept;
    void callbackFeedback(const vehicle_msgs::Feedback::ConstPtr& msg) noexcept;

  private:
    StandstillOrientationFreezer core_;

    std::optional<nav_msgs::Odometry> frozen_odometry_;

    ros::Subscriber sub_odom_;
    ros::Subscriber sub_feedback_;
    ros::Publisher pub_stabilized_orientation_;
    ros::Publisher pub_stabilized_odometry_;

    ros::NodeHandle nh_;
};
