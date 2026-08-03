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

#include <set>
#include <sstream>

#include "sensors/sensor.h"

#include "board.h"

Board::Board(BoardID id, BoardConfig config) : id_(id), config_(config)
{
}

Board::Board(const BoardDescriptionData& description,
             const std::map<FrameID, std::unique_ptr<Sensor>>& sensors,
             const Logger& logger) noexcept
    : id_(description.name), handheld_(description.handheld)
{
    std::set<std::string> processed_board_fields;
    std::vector<std::string> board_config_summaries;
    for (const auto& sensor_elem : sensors)
    {
        const std::string board_config_field_name = sensor_elem.second->board_config_field_name_;
        if (!processed_board_fields.insert(board_config_field_name).second)
        {
            continue;
        }

        const std::string board_config_summary = sensor_elem.second->augmentBoardConfig(config_, description);
        if (!board_config_summary.empty())
        {
            board_config_summaries.push_back(board_config_summary);
        }
    }

    if (logger)
    {
        std::stringstream board_summary_stream;
        for (std::size_t j = 0; j < board_config_summaries.size(); j++)
        {
            if (j > 0)
            {
                board_summary_stream << ", ";
            }
            board_summary_stream << board_config_summaries[j];
        }

        logger(LogMessage{LogLevel::Info,
                          "Config",
                          "Added new calibration target '" + id_ + "' with " + board_summary_stream.str() + "."});
    }
}

void Board::addParameterBlocks(ceres::Problem& optimization_problem, const bool set_all_board_poses_constant) noexcept
{
    for (auto& pose_elem : poses_)
    {
        Pose& board_pose = pose_elem.second;

        optimization_problem.AddParameterBlock(board_pose.translation.data(), 3);
#if CERES_VERSION_MAJOR >= 2
        optimization_problem.AddParameterBlock(board_pose.rotation.coeffs().data(), 4);
        optimization_problem.SetManifold(board_pose.rotation.coeffs().data(), new ceres::EigenQuaternionManifold());
#else
        optimization_problem.AddParameterBlock(
            board_pose.rotation.coeffs().data(), 4, new ceres::EigenQuaternionParameterization());
#endif

        if (set_all_board_poses_constant)
        {
            optimization_problem.SetParameterBlockConstant(board_pose.translation.data());
            optimization_problem.SetParameterBlockConstant(board_pose.rotation.coeffs().data());
        }
    }
}

void Board::eraseMeasurementIndex(const MeasurementIndex measurement_idx) noexcept
{
    poses_.erase(measurement_idx);
    initial_poses_.erase(measurement_idx);
}
