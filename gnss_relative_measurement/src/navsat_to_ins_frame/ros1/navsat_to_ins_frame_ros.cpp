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

#include <boost/bind.hpp>

#include <XmlRpcException.h>
#include <visualization_msgs/Marker.h>

#include <sensor_calib_msgs/CartesianPointMeasurement.h>
#include <sensor_calib_msgs/CartesianPointMeasurements.h>

#include "navsat_to_ins_frame_ros.h"

NavSatToInsFrameROS1::NavSatToInsFrameROS1(ros::NodeHandle& nh) noexcept : nh_(nh)
{
    std::string fix_topic;
    std::string orientation_topic;

    nh_.param("fix_topic", fix_topic, static_cast<std::string>("/sensor/ins/oxts_rt3000/gps"));
    nh_.param(
        "orientation_topic", orientation_topic, static_cast<std::string>("/localization/oxts/standstill_orientation"));

    sub_fix_ = nh_.subscribe<sensor_msgs::NavSatFix>(fix_topic, 1, &NavSatToInsFrameROS1::callbackSensorFix, this);
    sub_orientation_ = nh_.subscribe<geometry_msgs::QuaternionStamped>(
        orientation_topic, 1, &NavSatToInsFrameROS1::callbackSensorOrientation, this);

    pub_measurements_ = nh_.advertise<sensor_calib_msgs::CartesianPointMeasurements>("positions", 1, false);
    pub_markers_ = nh_.advertise<visualization_msgs::Marker>("antenna_markers", 1, true);

    parseBoardConfig();
    createAntennaSubscribers();
}

void NavSatToInsFrameROS1::callbackSensorFix(const sensor_msgs::NavSatFix::ConstPtr& msg) noexcept
{
    if (msg->status.status == sensor_msgs::NavSatStatus::STATUS_NO_FIX)
        return;

    last_fix_header_ = msg->header;
    core_.setSensorFix({msg->latitude, msg->longitude, msg->altitude});

    tryPublishMeasurements();
}

void NavSatToInsFrameROS1::callbackSensorOrientation(const geometry_msgs::QuaternionStamped::ConstPtr& msg) noexcept
{
    const auto& q = msg->quaternion;
    core_.setSensorOrientation(q.x, q.y, q.z, q.w);

    tryPublishMeasurements();
}

void NavSatToInsFrameROS1::callbackBoardFix(const sensor_msgs::NavSatFix::ConstPtr& msg,
                                            const NavSatToInsFrame::ReceiverID antenna_id) noexcept
{
    if (!msg)
        return;

    if (msg->status.status == sensor_msgs::NavSatStatus::STATUS_NO_FIX)
        return;

    core_.setAntennaFix(antenna_id, {msg->latitude, msg->longitude, msg->altitude});

    tryPublishMeasurements();
}

void NavSatToInsFrameROS1::parseBoardConfig() noexcept
{
    XmlRpc::XmlRpcValue board_config;
    if (!nh_.getParam("board_config", board_config))
    {
        ROS_FATAL("Failed to get parameter 'board_config'");
        ros::shutdown();
        std::exit(-1);
    }

    std::vector<NavSatToInsFrame::ReceiverID> antenna_ids;

    try
    {
        ROS_ASSERT(board_config.getType() == XmlRpc::XmlRpcValue::TypeArray);

        for (int32_t i = 0; i < board_config.size(); i++)
        {
            ROS_ASSERT(board_config[i].getType() == XmlRpc::XmlRpcValue::TypeStruct);
            const XmlRpc::XmlRpcValue& board_description = board_config[i];

            if (!board_description.hasMember("gnss_antennas"))
                continue;

            ROS_ASSERT(board_description["gnss_antennas"].getType() == XmlRpc::XmlRpcValue::TypeArray);
            const XmlRpc::XmlRpcValue& gnss_antennas = board_description[(std::string) "gnss_antennas"];

            for (int32_t j = 0; j < gnss_antennas.size(); j++)
            {
                ROS_ASSERT(gnss_antennas[j].getType() == XmlRpc::XmlRpcValue::TypeStruct);
                const XmlRpc::XmlRpcValue& antenna_desc = gnss_antennas[j];

                ROS_ASSERT(antenna_desc.hasMember("id"));
                ROS_ASSERT(antenna_desc["id"].getType() == XmlRpc::XmlRpcValue::TypeInt);
                const NavSatToInsFrame::ReceiverID antenna_id =
                    static_cast<NavSatToInsFrame::ReceiverID>(static_cast<int>(antenna_desc["id"]));

                if (std::find(antenna_ids.begin(), antenna_ids.end(), antenna_id) == antenna_ids.end())
                    antenna_ids.push_back(antenna_id);
            }
        }
    }
    catch (XmlRpc::XmlRpcException& e)
    {
        ROS_FATAL_STREAM("Error parsing board config: " << e.getMessage().c_str());
        ros::shutdown();
        std::exit(-1);
    }

    core_.setAntennaIds(antenna_ids);

    if (!core_.hasAntennas())
        ROS_WARN_STREAM("No gnss_antennas found in board_config. Node will not publish antenna relative positions.");
}

void NavSatToInsFrameROS1::createAntennaSubscribers() noexcept
{
    const std::string gnss_base_topic = nh_.resolveName("gnss_measurements");

    for (const NavSatToInsFrame::ReceiverID antenna_id : core_.antennaIds())
    {
        const std::string topic = gnss_base_topic + "/antenna_" + std::to_string(antenna_id);
        antenna_subs_[antenna_id] = nh_.subscribe<sensor_msgs::NavSatFix>(
            topic, 1, boost::bind(&NavSatToInsFrameROS1::callbackBoardFix, this, _1, antenna_id));
        ROS_INFO_STREAM("Subscribed GNSS antenna " << antenna_id << " on topic " << topic);
    }
}

void NavSatToInsFrameROS1::tryPublishMeasurements() noexcept
{
    if (!core_.ready() || !last_fix_header_)
        return;

    const std::vector<NavSatToInsFrame::RelativePoint> points = core_.computeRelativePoints();

    sensor_calib_msgs::CartesianPointMeasurements out_msg;
    out_msg.header = *last_fix_header_;

    visualization_msgs::Marker marker;
    marker.header = out_msg.header;
    marker.ns = "gnss_antennas_" + out_msg.header.frame_id;
    marker.id = 0;
    marker.type = visualization_msgs::Marker::SPHERE_LIST;
    marker.action = visualization_msgs::Marker::ADD;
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
        sensor_calib_msgs::CartesianPointMeasurement meas;
        meas.id = point.id;
        meas.point.x = point.x;
        meas.point.y = point.y;
        meas.point.z = point.z;
        out_msg.measured_points.push_back(meas);

        marker.points.push_back(meas.point);
    }

    pub_measurements_.publish(out_msg);
    pub_markers_.publish(marker);
}
