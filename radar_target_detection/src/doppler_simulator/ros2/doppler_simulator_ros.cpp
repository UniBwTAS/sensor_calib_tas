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

#include <visualization_msgs/msg/marker.hpp>
#include <yaml-cpp/yaml.h>

#include "doppler_simulator_ros.h"

DopplerSimulatorROS2::DopplerSimulatorROS2(const rclcpp::NodeOptions& options)
    : Node("doppler_simulator_detector", options)
{
    parseBoardConfig();

    const double allowed_deviation = declare_parameter<double>("allowed_deviation", 0.03);
    core_.setAllowedDeviation(allowed_deviation);

    param_cb_ =
        add_on_set_parameters_callback(std::bind(&DopplerSimulatorROS2::reconfigure, this, std::placeholders::_1));

    pub_marker_ = create_publisher<visualization_msgs::msg::Marker>("~/detection_markers", 1);

    const std::string radar_topic_name = declare_parameter<std::string>("topic", "/sensor/radar/umrr/detections");
    radar_sub_ = create_subscription<radar_msgs::msg::DetectionRecord>(
        radar_topic_name, 20, [this](const radar_msgs::msg::DetectionRecord::SharedPtr msg) { callbackRadar(msg); });

    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { callbackTimer(); });
}

void DopplerSimulatorROS2::parseBoardConfig()
{
    const std::string board_config_file = declare_parameter<std::string>("board_config_file", "");
    if (board_config_file.empty())
    {
        RCLCPP_WARN(get_logger(), "board_config_file is empty; no radar_targets loaded");
        return;
    }

    std::map<DopplerSimulator::TargetID, double> target_speeds;

    YAML::Node root = YAML::LoadFile(board_config_file);
    if (!root["boards"] || !root["boards"].IsSequence())
        return;

    for (const auto& board_description : root["boards"])
    {
        if (!board_description["radar_targets"] || !board_description["radar_targets"].IsSequence())
            continue;
        for (const auto& radar_target : board_description["radar_targets"])
        {
            if (!radar_target["id"] || !radar_target["speed"])
                continue;
            target_speeds[radar_target["id"].as<int>()] = radar_target["speed"].as<double>();
        }
    }

    core_.setTargetSpeeds(target_speeds);
}

rcl_interfaces::msg::SetParametersResult
DopplerSimulatorROS2::reconfigure(const std::vector<rclcpp::Parameter>& parameters) noexcept
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const rclcpp::Parameter& parameter : parameters)
        if (parameter.get_name() == "allowed_deviation")
            core_.setAllowedDeviation(parameter.as_double());

    return result;
}

void DopplerSimulatorROS2::callbackRadar(const radar_msgs::msg::DetectionRecord::SharedPtr msg)
{
    const std::string frame_id = msg->header.frame_id;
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
        pub_measurements_[frame_id] = create_publisher<sensor_calib_msgs::msg::PolarPointMeasurements>("~/" + topic, 1);
    }

    std::vector<DopplerSimulator::Detection> detections;
    detections.reserve(msg->detections.size());
    for (const auto& detection : msg->detections)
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

void DopplerSimulatorROS2::callbackTimer()
{
    for (const auto& output : core_.getAveragedMeasurements())
    {
        publishMeasurements(output);
        publishMarker(output);
    }
}

void DopplerSimulatorROS2::publishMeasurements(const DopplerSimulator::MeasurementsForSensor& output) noexcept
{
    sensor_calib_msgs::msg::PolarPointMeasurements target_measurements;
    target_measurements.header.frame_id = output.frame_id;
    target_measurements.header.stamp = now();

    for (const auto& m : output.measurements)
    {
        sensor_calib_msgs::msg::PolarPointMeasurement meas;
        meas.id = m.id;
        meas.range = m.range;
        meas.azimuth = m.azimuth;
        meas.elevation = m.elevation;
        target_measurements.measured_points.push_back(meas);
    }

    if (pub_measurements_.count(output.frame_id))
        pub_measurements_.at(output.frame_id)->publish(target_measurements);
}

void DopplerSimulatorROS2::publishMarker(const DopplerSimulator::MeasurementsForSensor& output) noexcept
{
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = output.frame_id;
    marker.header.stamp = now();
    marker.ns = "doppler_simulator_" + output.frame_id;
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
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
        geometry_msgs::msg::Point p;
        p.x = p_vec.x();
        p.y = p_vec.y();
        p.z = p_vec.z();
        marker.points.push_back(p);
    }

    pub_marker_->publish(marker);
}
