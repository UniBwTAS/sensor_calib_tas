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
#include <functional>
#include <memory>
#include <string>

#include "cartesian_3d.h"
#include "image_2d.h"
#include "polar_3d.h"
#include "sensor.h"

struct SensorType
{
    using FactoryFn = std::function<std::unique_ptr<Sensor>(const SensorConfigData&, const Logger&, const SensorType&)>;

    std::string sensor_name;
    std::string sensor_config_field_name;
    std::string board_config_field_name;
    std::string reference_point_name;
    VisualizationMarkerType visualization_type;
    FactoryFn factory;
};

template<typename T>
std::unique_ptr<Sensor> makeSensor(const SensorConfigData& config, const Logger& logger, const SensorType& sensor_type)
{
    return std::make_unique<T>(config, logger, sensor_type);
}

class SensorRegistry
{
  public:
    static inline const std::array<SensorType, 4> sensor_types{SensorType{
                                                                   "LiDAR",
                                                                   "lidars",
                                                                   "lidar_reference_points",
                                                                   "lidar_reference_points",
                                                                   VisualizationMarkerType::Sphere,
                                                                   &makeSensor<Cartesian3D>,
                                                               },
                                                               SensorType{
                                                                   "camera",
                                                                   "cameras",
                                                                   "layout",
                                                                   "apriltags",
                                                                   VisualizationMarkerType::Cube,
                                                                   &makeSensor<Image2D>,
                                                               },
                                                               SensorType{
                                                                   "radar",
                                                                   "radars",
                                                                   "radar_targets",
                                                                   "radar_targets",
                                                                   VisualizationMarkerType::Cube,
                                                                   &makeSensor<Polar3D>,
                                                               },
                                                               SensorType{
                                                                   "GNSS",
                                                                   "gnss",
                                                                   "gnss_antennas",
                                                                   "gnss_antennas",
                                                                   VisualizationMarkerType::Sphere,
                                                                   &makeSensor<Cartesian3D>,
                                                               }};

    static std::unique_ptr<Sensor> createSensorFromConfig(const SensorType& sensor_registry_entry,
                                                          const SensorConfigData& sensor_config,
                                                          const Logger& logger)
    {
        return sensor_registry_entry.factory(sensor_config, logger, sensor_registry_entry);
    }
};
