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

#include <XmlRpcException.h>
#include <visualization_msgs/Marker.h>

#include <sensor_calib_msgs/PolarPointMeasurement.h>
#include <sensor_calib_msgs/PolarPointMeasurements.h>

#include "doppler_simulator_ros.h"

DopplerSimulatorROS2::DopplerSimulatorROS2(ros::NodeHandle& nh) noexcept : nh_(nh)
{
    parseBoardConfig();

    reconfigure_server_ =
        std::make_unique<dynamic_reconfigure::Server<radar_target_detection::DopplerSimulatorConfig>>(nh);
    reconfigure_server_->setCallback(boost::bind(&DopplerSimulatorROS2::reconfigure, this, _1, _2));

    pub_marker_ = nh.advertise<visualization_msgs::Marker>("detection_markers", 1, true);

    std::string radar_topic_name;
    nh_.param("topic", radar_topic_name, static_cast<std::string>("/sensor/radar/umrr/detections"));
    radar_sub_ =
        nh_.subscribe<radar_msgs::DetectionRecord>(radar_topic_name, 20, &DopplerSimulatorROS2::callbackRadar, this);

    timer_ = nh_.createTimer(ros::Duration(1), &DopplerSimulatorROS2::callbackTimer, this);
}

void DopplerSimulatorROS2::parseBoardConfig()
{
    std::map<DopplerSimulator::TargetID, double> target_speeds;

    XmlRpc::XmlRpcValue board_config;
    if (!nh_.getParam("board_config", board_config))
    {
        ROS_FATAL("Failed to get parameter 'board_config'");
        ros::shutdown();
        std::exit(-1);
    }
    else
    {
        try
        {
            ROS_ASSERT(board_config.getType() == XmlRpc::XmlRpcValue::TypeArray);

            for (int32_t i = 0; i < board_config.size(); i++)
            {
                ROS_ASSERT(board_config[i].getType() == XmlRpc::XmlRpcValue::TypeStruct);
                const XmlRpc::XmlRpcValue& board_description = board_config[i];

                // Radar target
                if (board_description.hasMember("radar_targets"))
                {
                    ROS_ASSERT(board_description["radar_targets"].getType() == XmlRpc::XmlRpcValue::TypeArray);
                    const XmlRpc::XmlRpcValue& member_radar_targets = board_description[(std::string) "radar_targets"];

                    for (int32_t j = 0; j < member_radar_targets.size(); j++)
                    {
                        ROS_ASSERT(member_radar_targets[j].getType() == XmlRpc::XmlRpcValue::TypeStruct);
                        const XmlRpc::XmlRpcValue& radar_target = member_radar_targets[j];

                        ROS_ASSERT(radar_target["id"].getType() == XmlRpc::XmlRpcValue::TypeInt);
                        const int target_id = radar_target["id"];

                        ROS_ASSERT(radar_target["speed"].getType() == XmlRpc::XmlRpcValue::TypeDouble);
                        target_speeds[target_id] = radar_target["speed"];
                    }
                }
            }
        }
        catch (XmlRpc::XmlRpcException e)
        {
            ROS_FATAL_STREAM("Error parsing board config: " << e.getMessage().c_str());
            ros::shutdown();
            std::exit(-1);
        }
    }

    core_.setTargetSpeeds(target_speeds);
}

void DopplerSimulatorROS2::reconfigure(radar_target_detection::DopplerSimulatorConfig& config, uint32_t level)
{
    core_.setAllowedDeviation(config.allowed_deviation);
}

void DopplerSimulatorROS2::callbackRadar(const radar_msgs::DetectionRecord::ConstPtr& msg) noexcept
{
    const std::string& frame_id = msg->header.frame_id;
    if (!pub_measurements_.count(frame_id))
    {
        std::string topic = frame_id;
        if (!topic.empty() && topic[0] == '/')
            topic = topic.substr(1);
        const std::string prefix = "sensor/radar/";
        const std::size_t pos = topic.find(prefix);
        if (pos != std::string::npos)
            topic = topic.substr(pos + prefix.size());
        std::replace(topic.begin(), topic.end(), '/', '_');
        pub_measurements_[frame_id] = nh_.advertise<sensor_calib_msgs::PolarPointMeasurements>(topic, 1, false);
    }
    std::vector<DopplerSimulator::Detection> detections;
    detections.reserve(msg->detections.size());
    for (const radar_msgs::Detection& detection : msg->detections)
    {
        DopplerSimulator::Detection d;
        d.range = detection.range.value;
        d.azimuth = detection.azimuth.value;
        d.elevation = detection.elevation.value;
        d.radial_speed = detection.radial_speed.value;
        detections.push_back(d);
    }
    core_.addDetections(frame_id, detections);
}

void DopplerSimulatorROS2::callbackTimer(const ros::TimerEvent& event) noexcept
{
    for (const auto& output : core_.getAveragedMeasurements())
    {
        publishMeasurements(output);
        publishMarker(output);
    }
}

void DopplerSimulatorROS2::publishMeasurements(const DopplerSimulator::MeasurementsForSensor& output) noexcept
{
    sensor_calib_msgs::PolarPointMeasurements target_measurements;
    target_measurements.header.frame_id = output.frame_id;
    target_measurements.header.stamp = ros::Time::now();

    for (const auto& m : output.measurements)
    {
        sensor_calib_msgs::PolarPointMeasurement meas;
        meas.id = m.id;
        meas.range = m.range;
        meas.azimuth = m.azimuth;
        meas.elevation = m.elevation;
        target_measurements.measured_points.push_back(meas);
    }

    pub_measurements_.at(output.frame_id).publish(target_measurements);
}

void DopplerSimulatorROS2::publishMarker(const DopplerSimulator::MeasurementsForSensor& output) noexcept
{
    visualization_msgs::Marker marker;
    marker.header.frame_id = output.frame_id;
    marker.header.stamp = ros::Time::now();
    marker.ns = "doppler_simulator_" + output.frame_id;
    marker.id = 0;
    marker.type = visualization_msgs::Marker::CUBE_LIST;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.1;
    marker.scale.y = 0.1;
    marker.scale.z = 0.1;
    marker.color.a = 1.0;
    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;

    for (const auto& p_vec : output.marker_points)
    {
        geometry_msgs::Point p;
        p.x = p_vec.x();
        p.y = p_vec.y();
        p.z = p_vec.z();
        marker.points.push_back(p);
    }

    pub_marker_.publish(marker);
}
