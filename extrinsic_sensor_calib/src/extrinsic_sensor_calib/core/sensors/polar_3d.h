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

#include <cmath>
#include <optional>

#include <boost/serialization/base_object.hpp>
#include <boost/serialization/export.hpp>

#include "sensor.h"

struct SensorType;

struct PolarCoordinate
{
    double range;
    double azimuth;
    double elevation;

    PolarCoordinate() : range(0), azimuth(0), elevation(0)
    {
    }
    PolarCoordinate(double r, double a, double e) : range(r), azimuth(a), elevation(e)
    {
    }

    PolarCoordinate& operator+=(const PolarCoordinate& rhs) noexcept
    {
        range += rhs.range;
        azimuth += rhs.azimuth;
        elevation += rhs.elevation;
        return *this;
    }
    PolarCoordinate& operator/=(const int i) noexcept
    {
        range /= i;
        azimuth /= i;
        elevation /= i;
        return *this;
    }

    Eigen::Vector3d cartesian() const noexcept
    {
        return {range * std::cos(azimuth) * std::cos(elevation),
                range * std::sin(azimuth) * std::cos(elevation),
                range * std::sin(elevation)};
    }

    template<typename Archive>
    void serialize(Archive& ar, const unsigned int /*version*/)
    {
        ar & range;
        ar & azimuth;
        ar & elevation;
    }
};

using Polar3DBoardMeasurement = std::map<BoardPointID, PolarCoordinate>;

struct Polar3DMeasurement
{
    std::map<BoardID, Polar3DBoardMeasurement> detections;

    template<typename Archive>
    void serialize(Archive& ar, const unsigned int /*version*/)
    {
        ar & detections;
    }
};

struct Polar3DDetections
{
    double stamp_sec{0.0};
    Polar3DBoardMeasurement detections;
};

inline Eigen::Vector3d toVisualizationPosition(const PolarCoordinate& coordinate) noexcept
{
    return coordinate.cartesian();
}

class Polar3D : public TypedSensor<Polar3DMeasurement, Polar3DDetections>
{
  public:
    Polar3D() = default;
    Polar3D(FrameID frame_id,
            PolarCoordinate sigma_polar,
            std::string board_config_field_name,
            std::string reference_point_name,
            VisualizationMarkerType visualization_type);
    Polar3D(const SensorConfigData& config, const Logger& logger, const SensorType& sensor_type);

    std::optional<Pose> getBoardPoseFromLastMeasurement(const BoardID& board_id,
                                                        const BoardConfig& board_config) const noexcept override;
    MeasurementResidualBlocks addResidualBlocks(ceres::Problem& optimization_problem,
                                                std::map<BoardID, Board>& boards,
                                                bool solve) noexcept override;
    SensorResidualData evaluateResiduals(ceres::Problem& optimization_problem,
                                         const MeasurementResidualBlocks& measurement_residual_blocks,
                                         const std::map<BoardID, Board>& boards) const noexcept override;
    template<typename Archive>
    void serialize(Archive& ar, const unsigned int /*version*/)
    {
        ar& boost::serialization::base_object<TypedSensor<Polar3DMeasurement, Polar3DDetections>>(*this);
        ar & sigma_polar_;
    }

  private:
    PolarCoordinate sigma_polar_;
};

BOOST_CLASS_EXPORT_KEY(Polar3D)
BOOST_CLASS_VERSION(Polar3D, 1)
