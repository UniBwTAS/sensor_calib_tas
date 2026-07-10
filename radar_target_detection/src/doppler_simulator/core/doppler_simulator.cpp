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

#include <cmath>

#include "doppler_simulator.h"

void DopplerSimulator::setAllowedDeviation(const double allowed_deviation) noexcept
{
    allowed_deviation_ = allowed_deviation;
}

void DopplerSimulator::setTargetSpeeds(const std::map<TargetID, double>& target_speeds) noexcept
{
    target_speeds_ = target_speeds;
}

void DopplerSimulator::addDetections(const FrameID& frame_id, const std::vector<Detection>& detections) noexcept
{
    if (!target_measurements_.count(frame_id))
    {
        for (const auto& target_elem : target_speeds_)
        {
            target_measurements_[frame_id][target_elem.first] = std::vector<PolarMeasurement>{};
        }
    }

    for (const Detection& detection : detections)
    {
        for (const auto& target_elem : target_speeds_)
        {
            const TargetID target_id = target_elem.first;
            const double target_speed = target_elem.second;

            if (std::abs(detection.radial_speed - target_speed) <= allowed_deviation_)
            {
                PolarMeasurement measurement;
                measurement.id = target_id;
                measurement.range = detection.range;
                measurement.azimuth = detection.azimuth;
                measurement.elevation = detection.elevation;
                target_measurements_[frame_id][target_id].push_back(measurement);
            }
        }
    }
}

std::vector<DopplerSimulator::MeasurementsForSensor> DopplerSimulator::getAveragedMeasurements() noexcept
{
    std::vector<MeasurementsForSensor> outputs;

    for (auto& measurements_of_sensor_elem : target_measurements_)
    {
        MeasurementsForSensor output;
        output.frame_id = measurements_of_sensor_elem.first;

        for (auto& measurements_for_target_elem : measurements_of_sensor_elem.second)
        {
            const TargetID target_id = measurements_for_target_elem.first;
            const int n = measurements_for_target_elem.second.size();

            if (n > 0)
            {
                double sum_range = 0.0;
                double sum_azimuth = 0.0;
                double sum_elevation = 0.0;

                for (const PolarMeasurement& measurement : measurements_for_target_elem.second)
                {
                    sum_range += measurement.range;
                    sum_azimuth += measurement.azimuth;
                    sum_elevation += measurement.elevation;

                    output.marker_points.push_back(Eigen::Vector3d{
                        measurement.range * std::cos(measurement.azimuth) * std::cos(measurement.elevation),
                        measurement.range * std::sin(measurement.azimuth) * std::cos(measurement.elevation),
                        measurement.range * std::sin(measurement.elevation)});
                }

                PolarMeasurement averaged;
                averaged.id = target_id;
                averaged.range = sum_range / n;
                averaged.azimuth = sum_azimuth / n;
                averaged.elevation = sum_elevation / n;
                output.measurements.push_back(averaged);
            }

            measurements_for_target_elem.second.clear();
        }

        outputs.push_back(output);
    }

    return outputs;
}
