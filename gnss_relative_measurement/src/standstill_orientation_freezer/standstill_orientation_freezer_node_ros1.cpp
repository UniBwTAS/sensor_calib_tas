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

#include "ros1/standstill_orientation_freezer_ros.h"

int main(int argc, char** argv)
{
    ros::init(argc, argv, "standstill_orientation_freezer");
    ros::NodeHandle nh("~");

    StandstillOrientationFreezerROS1 node(nh);

    ros::spin();

    return 0;
}
