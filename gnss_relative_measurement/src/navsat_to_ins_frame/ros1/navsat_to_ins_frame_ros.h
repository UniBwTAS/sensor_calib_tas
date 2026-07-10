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

#include <geometry_msgs/QuaternionStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <std_msgs/Header.h>

#include "navsat_to_ins_frame.h"

class NavSatToInsFrameROS1
{
  public:
    NavSatToInsFrameROS1(ros::NodeHandle& nh) noexcept;

    void callbackSensorFix(const sensor_msgs::NavSatFix::ConstPtr& msg) noexcept;
    void callbackSensorOrientation(const geometry_msgs::QuaternionStamped::ConstPtr& msg) noexcept;
    void callbackBoardFix(const sensor_msgs::NavSatFix::ConstPtr& msg, NavSatToInsFrame::ReceiverID antenna_id) noexcept;

  private:
    void parseBoardConfig() noexcept;
    void createAntennaSubscribers() noexcept;
    void tryPublishMeasurements() noexcept;

    NavSatToInsFrame core_;

    std::optional<std_msgs::Header> last_fix_header_;

    std::map<NavSatToInsFrame::ReceiverID, ros::Subscriber> antenna_subs_;
    ros::Subscriber sub_fix_;
    ros::Subscriber sub_orientation_;
    ros::Publisher pub_measurements_;
    ros::Publisher pub_markers_;

    ros::NodeHandle nh_;
};
