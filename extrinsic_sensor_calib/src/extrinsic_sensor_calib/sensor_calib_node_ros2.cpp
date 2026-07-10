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

#include <rclcpp/rclcpp.hpp>

#include "ros2/sensor_calib_ros.h"

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("extrinsic_sensor_calib");

    SensorCalibROS2 sensor_calib(node);

    rclcpp::Rate loop_rate(5);

    while (rclcpp::ok())
    {
        rclcpp::spin_some(node);

        sensor_calib.publishResults();

        loop_rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}
