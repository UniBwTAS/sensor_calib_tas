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

#include <optional>
#include <string>

#include <boost/serialization/base_object.hpp>
#include <boost/serialization/export.hpp>

#include "sensor.h"

struct SensorType;
using CartesianCoordinate = Eigen::Vector3d;
using Cartesian3DBoardMeasurement = std::map<BoardPointID, CartesianCoordinate>;

struct Cartesian3DMeasurement
{
    std::map<BoardID, Cartesian3DBoardMeasurement> detections;

    template<typename Archive>
    void serialize(Archive& ar, const unsigned int /*version*/)
    {
        ar & detections;
    }
};

struct Cartesian3DDetections
{
    double stamp_sec{0.0};
    Cartesian3DBoardMeasurement detections;
};

class Cartesian3D : public TypedSensor<Cartesian3DMeasurement, Cartesian3DDetections>
{
  public:
    Cartesian3D() = default;
    Cartesian3D(FrameID frame_id,
                CartesianCoordinate sigma_meter,
                std::string board_config_field_name,
                std::string reference_point_name,
                VisualizationMarkerType visualization_type);
    Cartesian3D(const SensorConfigData& config, const Logger& logger, const SensorType& sensor_type);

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
        ar& boost::serialization::base_object<TypedSensor<Cartesian3DMeasurement, Cartesian3DDetections>>(*this);
        ar & sigma_meter_;
    }

  private:
    CartesianCoordinate sigma_meter_{CartesianCoordinate::Zero()};
};

BOOST_CLASS_EXPORT_KEY(Cartesian3D)
BOOST_CLASS_VERSION(Cartesian3D, 1)
