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
#include <string>

#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <sensor_msgs/NavSatFix.h>
#include <std_msgs/Header.h>

#include "navsat_to_local_utm.h"

class NavSatToLocalUtmROS1
{
  public:
    NavSatToLocalUtmROS1(ros::NodeHandle& nh) noexcept;

    void callbackGnssFix(const sensor_msgs::NavSatFix::ConstPtr& msg, ReceiverID gnss_id) noexcept;

  private:
    void parseBoardConfig() noexcept;
    void createGnssSubscribers() noexcept;
    void publishMeasurements(const std_msgs::Header& header) noexcept;

    NavSatToLocalUtm core_;

    std::string frame_id_;
    bool origin_published_{false};

    std::map<ReceiverID, ros::Subscriber> gnss_subs_;
    ros::Publisher pub_measurements_;
    ros::Publisher pub_origin_;
    tf2_ros::StaticTransformBroadcaster static_tf_broadcaster_;
    ros::Publisher pub_markers_;

    ros::NodeHandle nh_;
};
