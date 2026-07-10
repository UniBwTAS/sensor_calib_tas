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

#include <array>
#include <cmath>

#include "standstill_orientation_freezer.h"

bool StandstillOrientationFreezer::isStatic(const std::array<double, 4>& wheel_speeds,
                                            const double gyro_yawrate) noexcept
{
    for (const double wheel_speed : wheel_speeds)
        // hard 0.0 comparison due to the discrete measurement principle (as in egomotion)
        if (wheel_speed != 0.0)
            return false;

    return std::abs(gyro_yawrate) < (2.0 / 180.0 * M_PI);
}

StandstillOrientationFreezer::Quaternion StandstillOrientationFreezer::stabilize(const Quaternion& live) noexcept
{
    if (vehicle_is_static_)
    {
        if (!frozen_orientation_)
            frozen_orientation_ = live;

        return *frozen_orientation_;
    }

    frozen_orientation_ = live;
    return live;
}
