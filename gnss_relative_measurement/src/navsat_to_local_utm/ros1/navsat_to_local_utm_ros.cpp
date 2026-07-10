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

#include <iomanip>

#include <XmlRpcException.h>
#include <geometry_msgs/TransformStamped.h>
#include <visualization_msgs/Marker.h>

#include <sensor_calib_msgs/CartesianPointMeasurement.h>
#include <sensor_calib_msgs/CartesianPointMeasurements.h>
#include <sensor_calib_msgs/UtmPoint.h>

#include "navsat_to_local_utm_ros.h"

NavSatToLocalUtmROS1::NavSatToLocalUtmROS1(ros::NodeHandle& nh) noexcept : nh_(nh)
{
    nh_.param("frame_id", frame_id_, static_cast<std::string>("local_utm"));
    nh_.param("geoid_height", core_.geoid_height_, 0.0);

    pub_measurements_ = nh_.advertise<sensor_calib_msgs::CartesianPointMeasurements>("positions", 1, false);
    pub_markers_ = nh_.advertise<visualization_msgs::Marker>("antenna_markers", 1, true);
    pub_origin_ = nh_.advertise<sensor_calib_msgs::UtmPoint>("origin", 1, true);

    parseBoardConfig();
    createGnssSubscribers();
}

void NavSatToLocalUtmROS1::callbackGnssFix(const sensor_msgs::NavSatFix::ConstPtr& msg,
                                            const ReceiverID gnss_id) noexcept
{
    if (!msg)
        return;

    if (msg->status.status == sensor_msgs::NavSatStatus::STATUS_NO_FIX)
        return;

    core_.gnss_fixes_[gnss_id] = {msg->latitude, msg->longitude, msg->altitude};

    publishMeasurements(msg->header);
}

void NavSatToLocalUtmROS1::parseBoardConfig() noexcept
{
    XmlRpc::XmlRpcValue board_config;
    if (!nh_.getParam("board_config", board_config))
    {
        ROS_FATAL("Failed to get parameter 'board_config'");
        ros::shutdown();
        std::exit(-1);
    }

    std::vector<ReceiverID> gnss_ids;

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
                const XmlRpc::XmlRpcValue& gnss_desc = gnss_antennas[j];

                ROS_ASSERT(gnss_desc.hasMember("id"));
                ROS_ASSERT(gnss_desc["id"].getType() == XmlRpc::XmlRpcValue::TypeInt);
                const ReceiverID gnss_id =
                    static_cast<ReceiverID>(static_cast<int>(gnss_desc["id"]));

                if (std::find(gnss_ids.begin(), gnss_ids.end(), gnss_id) == gnss_ids.end())
                    gnss_ids.push_back(gnss_id);
            }
        }
    }
    catch (XmlRpc::XmlRpcException& e)
    {
        ROS_FATAL_STREAM("Error parsing board config: " << e.getMessage().c_str());
        ros::shutdown();
        std::exit(-1);
    }

    core_.gnss_ids_ = gnss_ids;

    if (core_.gnss_ids_.empty())
        ROS_WARN_STREAM("No gnss_antennas found in board_config. Node will not publish antenna absolute positions.");
}

void NavSatToLocalUtmROS1::createGnssSubscribers() noexcept
{
    const std::string gnss_base_topic = nh_.resolveName("gnss_measurements");

    for (const ReceiverID gnss_id : core_.gnss_ids_)
    {
        const std::string topic = gnss_base_topic + "/antenna_" + std::to_string(gnss_id);
        gnss_subs_[gnss_id] = nh_.subscribe<sensor_msgs::NavSatFix>(
            topic, 1, boost::bind(&NavSatToLocalUtmROS1::callbackGnssFix, this, _1, gnss_id));
        ROS_INFO_STREAM("Subscribed GNSS antenna " << gnss_id << " on topic " << topic);
    }
}

void NavSatToLocalUtmROS1::publishMeasurements(const std_msgs::Header& header) noexcept
{
    const std::vector<LocalPoint> points = core_.computeLocalPoints();

    if (!origin_published_ && core_.origin_)
    {
        sensor_calib_msgs::UtmPoint origin_msg;
        origin_msg.header.stamp = header.stamp;
        origin_msg.header.frame_id = frame_id_;
        origin_msg.easting = core_.origin_->x;
        origin_msg.northing = core_.origin_->y;
        origin_msg.altitude = core_.origin_->z;
        origin_msg.zone = core_.origin_->zone;
        origin_msg.north_hemisphere = core_.origin_->north_hemisphere;
        origin_msg.latitude = core_.origin_fix_->latitude;
        origin_msg.longitude = core_.origin_fix_->longitude;
        pub_origin_.publish(origin_msg);
        origin_published_ = true;
        ROS_INFO_STREAM("UTM origin frozen at E=" << std::fixed << std::setprecision(3) << core_.origin_->x
                                                 << " N=" << core_.origin_->y << " alt=" << core_.origin_->z
                                                 << " zone=" << core_.origin_->zone
                                                 << (core_.origin_->north_hemisphere ? "N" : "S"));

        if (frame_id_ != "utm")
        {
            geometry_msgs::TransformStamped anchor;
            anchor.header.stamp = header.stamp;
            anchor.header.frame_id = "utm";
            anchor.child_frame_id = frame_id_;
            anchor.transform.translation.x = core_.origin_->x;
            anchor.transform.translation.y = core_.origin_->y;
            anchor.transform.translation.z = core_.origin_->z;
            anchor.transform.rotation.w = 1.0;
            static_tf_broadcaster_.sendTransform(anchor);
            ROS_INFO_STREAM("Broadcasting static tf utm -> " << frame_id_ << " (absolute anchor)");
        }
        else
        {
            ROS_INFO_STREAM("frame_id is 'utm', not broadcasting an absolute anchor tf");
        }
    }

    sensor_calib_msgs::CartesianPointMeasurements out_msg;
    out_msg.header.stamp = header.stamp;
    out_msg.header.frame_id = frame_id_;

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

    for (const LocalPoint& point : points)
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
