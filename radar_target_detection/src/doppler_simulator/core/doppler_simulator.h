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

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Core>

class DopplerSimulator
{
  public:
    using FrameID = std::string;
    using TargetID = std::int16_t;

    struct Detection
    {
        double range{0.0};
        double azimuth{0.0};
        double elevation{0.0};
        double radial_speed{0.0};
    };

    struct PolarMeasurement
    {
        TargetID id{0};
        double range{0.0};
        double azimuth{0.0};
        double elevation{0.0};
    };

    struct MeasurementsForSensor
    {
        FrameID frame_id;
        std::vector<PolarMeasurement> measurements;
        std::vector<Eigen::Vector3d> marker_points;
    };

    void setAllowedDeviation(const double allowed_deviation) noexcept;
    void setTargetSpeeds(const std::map<TargetID, double>& target_speeds) noexcept;

    void addDetections(const FrameID& frame_id, const std::vector<Detection>& detections) noexcept;
    std::vector<MeasurementsForSensor> getAveragedMeasurements() noexcept;

  private:
    double allowed_deviation_{0.0};
    std::map<TargetID, double> target_speeds_;
    std::map<FrameID, std::map<TargetID, std::vector<PolarMeasurement>>> target_measurements_;
};
