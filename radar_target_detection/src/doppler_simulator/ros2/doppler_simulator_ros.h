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
#include <vector>

#include <radar_msgs/msg/detection_record.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <sensor_calib_msgs/msg/polar_point_measurement.hpp>
#include <sensor_calib_msgs/msg/polar_point_measurements.hpp>

#include "../core/doppler_simulator.h"

class DopplerSimulatorROS2 : public rclcpp::Node
{
  public:
    DopplerSimulatorROS2(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  private:
    void parseBoardConfig();
    rcl_interfaces::msg::SetParametersResult reconfigure(const std::vector<rclcpp::Parameter>& parameters) noexcept;
    void callbackRadar(const radar_msgs::msg::DetectionRecord::SharedPtr msg);
    void callbackTimer();
    void publishMeasurements(const DopplerSimulator::MeasurementsForSensor& output) noexcept;
    void publishMarker(const DopplerSimulator::MeasurementsForSensor& output) noexcept;

    DopplerSimulator core_;

    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
    rclcpp::Subscription<radar_msgs::msg::DetectionRecord>::SharedPtr radar_sub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_marker_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::map<std::string, rclcpp::Publisher<sensor_calib_msgs::msg::PolarPointMeasurements>::SharedPtr>
        pub_measurements_;
};
