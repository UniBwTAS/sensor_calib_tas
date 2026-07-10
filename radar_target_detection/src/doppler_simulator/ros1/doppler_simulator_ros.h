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

#include <memory>

#include <dynamic_reconfigure/server.h>
#include <ros/ros.h>

#include <radar_msgs/DetectionRecord.h>

#include <radar_target_detection/DopplerSimulatorConfig.h>

#include "../core/doppler_simulator.h"

class DopplerSimulatorROS2
{
  public:
    DopplerSimulatorROS2(ros::NodeHandle& nh) noexcept;

  private:
    void parseBoardConfig();
    void reconfigure(radar_target_detection::DopplerSimulatorConfig& config, uint32_t level);
    void callbackRadar(const radar_msgs::DetectionRecord::ConstPtr& msg) noexcept;
    void callbackTimer(const ros::TimerEvent& event) noexcept;
    void publishMeasurements(const DopplerSimulator::MeasurementsForSensor& output) noexcept;
    void publishMarker(const DopplerSimulator::MeasurementsForSensor& output) noexcept;

    DopplerSimulator core_;

    std::unique_ptr<dynamic_reconfigure::Server<radar_target_detection::DopplerSimulatorConfig>> reconfigure_server_;
    std::map<std::string, ros::Publisher> pub_measurements_;
    ros::Publisher pub_marker_;
    ros::Subscriber radar_sub_;
    ros::Timer timer_;

    ros::NodeHandle nh_;
};
