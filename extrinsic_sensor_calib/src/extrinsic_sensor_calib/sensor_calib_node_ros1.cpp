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

#include <ros/ros.h>

#include "ros1/sensor_calib_ros.h"

int main(int argc, char** argv)
{
    ros::init(argc, argv, "extrinsic_sensor_calib");
    ros::NodeHandle nh("~");

    SensorCalibROS sensor_calib(nh);

    ros::Rate loop_rate(5);

    while (ros::ok())
    {
        ros::spinOnce();

        sensor_calib.publishResults();

        loop_rate.sleep();
    }

    return 0;
}
