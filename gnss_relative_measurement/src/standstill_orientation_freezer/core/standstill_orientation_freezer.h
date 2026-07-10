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

#include <array>
#include <optional>

/**
 * ROS-agnostic core of the standstill orientation freezer.
 *
 * The INS orientation drifts while the vehicle is stationary, so the orientation
 * is frozen as soon as standstill is detected (all wheel speeds zero and the
 * gyro yaw rate below a small threshold) and the frozen value is reused until the
 * vehicle moves again.
 */
class StandstillOrientationFreezer
{
  public:
    struct Quaternion
    {
        double x{0.0};
        double y{0.0};
        double z{0.0};
        double w{1.0};
    };

    /// Standstill decision from the four wheel speeds and the gyro yaw rate.
    static bool isStatic(const std::array<double, 4>& wheel_speeds, double gyro_yawrate) noexcept;

    void setVehicleStatic(bool is_static) noexcept
    {
        vehicle_is_static_ = is_static;
    }
    bool vehicleIsStatic() const noexcept
    {
        return vehicle_is_static_;
    }

    /**
     * Orientation to publish: the frozen orientation while the vehicle is static,
     * otherwise the live orientation (which is also stored as the new reference).
     */
    Quaternion stabilize(const Quaternion& live) noexcept;

  private:
    bool vehicle_is_static_{false};
    std::optional<Quaternion> frozen_orientation_;
};
