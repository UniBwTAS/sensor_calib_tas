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

#include <map>
#include <memory>
#include <string>

#include <ceres/ceres.h>

#include "types.h"

class Sensor;

struct BoardPointConfig
{
    double size{0.1};
    Pose pose;

    template<typename Archive>
    void serialize(Archive& ar, const unsigned int /*version*/)
    {
        ar & size;
        ar & pose;
    }
};

using BoardConfig = std::map<std::string, std::map<BoardPointID, BoardPointConfig>>;

class Board
{
  public:
    Board() = default;
    Board(BoardID id, BoardConfig config);
    Board(const BoardDescriptionData& description,
          const std::map<FrameID, std::unique_ptr<Sensor>>& sensors,
          const Logger& logger) noexcept;

    void addParameterBlocks(ceres::Problem& optimization_problem, bool set_all_board_poses_constant) noexcept;
    void eraseMeasurementIndex(MeasurementIndex measurement_idx) noexcept;

    template<typename Archive>
    void serialize(Archive& ar, const unsigned int version)
    {
        ar & id_;
        ar & config_;
        ar & poses_;
        ar & initial_poses_;
        if (version >= 1)
        {
            ar & handheld_;
        }
    }

    BoardID id_;
    BoardConfig config_;
    bool handheld_{false};
    std::map<MeasurementIndex, Pose> poses_;
    std::map<MeasurementIndex, Pose> initial_poses_;
};

BOOST_CLASS_VERSION(Board, 1)
