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

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <utility>

#include "../covariance.h"
#include "sensor.h"

Sensor::Sensor(FrameID frame_id,
               std::string board_config_field_name,
               std::string reference_point_name,
               const VisualizationMarkerType visualization_type)
    : frame_id_(frame_id),
      board_config_field_name_(board_config_field_name),
      reference_point_name_(reference_point_name),
      visualization_type_(visualization_type)
{
}

void Sensor::setLogger(Logger logger) noexcept
{
    logger_ = logger;
}

/// Calibration
void Sensor::addParameterBlocks(ceres::Problem& optimization_problem,
                                const bool set_sensor_pose_constant,
                                const bool /*set_intrinsics_constant*/) noexcept
{
    optimization_problem.AddParameterBlock(pose_.translation.data(), 3);
#if CERES_VERSION_MAJOR >= 2
    optimization_problem.AddParameterBlock(pose_.rotation.coeffs().data(), 4);
    optimization_problem.SetManifold(pose_.rotation.coeffs().data(), new ceres::EigenQuaternionManifold());
#else
    optimization_problem.AddParameterBlock(
        pose_.rotation.coeffs().data(), 4, new ceres::EigenQuaternionParameterization());
#endif

    if (set_sensor_pose_constant || (!optimize_pose_.optimize_translation_x && !optimize_pose_.optimize_translation_y &&
                                     !optimize_pose_.optimize_translation_z))
    {
        optimization_problem.SetParameterBlockConstant(pose_.translation.data());
    }
    else
    {
        std::vector<int> constant_translation_indices;
        if (!optimize_pose_.optimize_translation_x)
        {
            constant_translation_indices.push_back(0);
        }
        if (!optimize_pose_.optimize_translation_y)
        {
            constant_translation_indices.push_back(1);
        }
        if (!optimize_pose_.optimize_translation_z)
        {
            constant_translation_indices.push_back(2);
        }
        if (!constant_translation_indices.empty())
        {
#if CERES_VERSION_MAJOR >= 2
            optimization_problem.SetManifold(pose_.translation.data(),
                                             new ceres::SubsetManifold(3, constant_translation_indices));
#else
            optimization_problem.SetParameterization(
                pose_.translation.data(), new ceres::SubsetParameterization(3, constant_translation_indices));
#endif
        }
    }

    if (set_sensor_pose_constant || !optimize_pose_.optimize_rotation)
    {
        optimization_problem.SetParameterBlockConstant(pose_.rotation.coeffs().data());
    }
}

void Sensor::extractUncertainties(NormalEquationsCovariance& covariance,
                                  ceres::Problem& optimization_problem) noexcept
{
    pose_sigma_ = {};

    const double* translation = pose_.translation.data();
    if (optimization_problem.HasParameterBlock(translation) &&
        !optimization_problem.IsParameterBlockConstant(const_cast<double*>(translation)))
    {
        std::vector<int> free_axes;
        if (optimize_pose_.optimize_translation_x)
            free_axes.push_back(0);
        if (optimize_pose_.optimize_translation_y)
            free_axes.push_back(1);
        if (optimize_pose_.optimize_translation_z)
            free_axes.push_back(2);

        std::vector<double> covariance_block(free_axes.size() * free_axes.size());
        if (!free_axes.empty() &&
            covariance.getBlockInTangentSpace(translation, translation, covariance_block.data()))
        {
            for (std::size_t i = 0; i < free_axes.size(); i++)
            {
                pose_sigma_[free_axes[i]] = std::sqrt(std::max(0.0, covariance_block[i * free_axes.size() + i]));
            }
        }
    }

    const double* rotation = pose_.rotation.coeffs().data();
    if (optimization_problem.HasParameterBlock(rotation) && !optimization_problem.IsParameterBlockConstant(const_cast<double*>(rotation)))
    {
        double covariance_block[9];
        if (covariance.getBlockInTangentSpace(rotation, rotation, covariance_block))
        {
            for (int i = 0; i < 3; i++)
            {
                // The ceres quaternion tangent is half the physical rotation angle.
                pose_sigma_[3 + i] = 2.0 * std::sqrt(std::max(0.0, covariance_block[i * 3 + i]));
            }
        }
    }
}

void Sensor::clearUncertainties() noexcept
{
    pose_sigma_ = {};
}

std::optional<EstimatedPoseData> Sensor::estimatedPose(const Sensor& reference_sensor) const noexcept
{
    if (reference_sensor.frame_id_ == frame_id_)
    {
        return std::nullopt;
    }

    Pose pose_in_vehicle_coordinate_system = pose_;
    const Eigen::Quaterniond reference_sensor_to_vehicle =
        reference_sensor.coordinateSystemRotationToVehicleCoordinates();
    pose_in_vehicle_coordinate_system.translation =
        reference_sensor_to_vehicle.inverse() * pose_in_vehicle_coordinate_system.translation;
    pose_in_vehicle_coordinate_system.rotation =
        reference_sensor_to_vehicle.inverse() * pose_in_vehicle_coordinate_system.rotation;

    const Eigen::Quaterniond this_sensor_to_vehicle = coordinateSystemRotationToVehicleCoordinates();
    pose_in_vehicle_coordinate_system.rotation = pose_in_vehicle_coordinate_system.rotation * this_sensor_to_vehicle;

    return EstimatedPoseData{frame_id_, pose_, pose_in_vehicle_coordinate_system, pose_sigma_};
}

/// Queries
Pose Sensor::getZeroPose() noexcept
{
    return Pose();
}

/// Visualization
std::vector<VisualizationMarker> Sensor::measurementVisualizationMarkers(const std::map<BoardID, Board>& /*boards*/,
                                                                         int /*measurement_idx_to_debug*/,
                                                                         int /*measurement_id_to_debug*/,
                                                                         std::size_t /*num_board_poses*/) const noexcept
{
    return {};
}

std::vector<VisualizationMarker> Sensor::expectedVisualizationMarkers(const std::map<BoardID, Board>& boards,
                                                                      const int measurement_idx_to_debug) const noexcept
{
    std::vector<VisualizationMarker> markers;
    for (const auto& board_elem : boards)
    {
        if (board_elem.second.poses_.empty())
        {
            continue;
        }

        int measurement_idx = std::min(measurement_idx_to_debug, int(board_elem.second.poses_.size()) - 1);
        if (measurement_idx == -1)
        {
            measurement_idx = board_elem.second.poses_.size() - 1;
        }

        if (!board_elem.second.config_.count(board_config_field_name_))
            continue;
        const std::map<BoardPointID, BoardPointConfig>& board_points =
            board_elem.second.config_.at(board_config_field_name_);
        if (board_points.empty())
            continue;

        const std::string expected_marker_ns_prefix{reference_point_name_ + "_from_"};
        for (const auto& point_elem : board_points)
        {
            const double point_size = point_elem.second.size;

            std::ostringstream frame_id;
            frame_id << board_elem.first << "_" << std::setw(3) << std::setfill('0') << measurement_idx;
            markers.push_back(VisualizationMarker(frame_id.str(),
                                                  expected_marker_ns_prefix + board_elem.first,
                                                  static_cast<int>(markers.size()),
                                                  visualization_type_,
                                                  point_elem.second.pose.translation,
                                                  Eigen::Vector3d::Constant(point_size)));
        }
    }

    return markers;
}

std::optional<DebugImageData> Sensor::debugImage(const std::map<BoardID, Board>& /*boards*/,
                                                 int /*measurement_idx_to_debug*/,
                                                 int /*measurement_id_to_debug*/,
                                                 std::size_t /*num_board_poses*/,
                                                 bool /*show_camera_image_in_debug_image*/,
                                                 bool /*show_error_lines*/,
                                                 bool /*show_pred_corner_points*/,
                                                 bool /*show_measured_corner_points*/,
                                                 bool /*show_all_measurements*/,
                                                 const VisualizationColor& /*measurement_color*/,
                                                 const VisualizationColor& /*prediction_color*/,
                                                 const VisualizationColor& /*accumulated_color*/,
                                                 const VisualizationColor& /*error_color*/) const noexcept
{
    return std::nullopt;
}

/// Helpers
std::string Sensor::augmentBoardConfig(BoardConfig& board_config,
                                       const BoardDescriptionData& board_description) const noexcept
{
    if (!board_description.members.count(board_config_field_name_))
    {
        return "";
    }

    for (const BoardElementConfigData& member : board_description.members.at(board_config_field_name_))
    {
        const std::function<double(const char*, double)> param = [&](const char* name, const double default_val)
        { return member.numeric_params.count(name) ? member.numeric_params.at(name) : default_val; };

        BoardPointConfig& point = board_config[board_config_field_name_][member.id];
        point.size = param("size", 0.1);
        point.pose.translation = Eigen::Vector3d(param("x", 0.0), param("y", 0.0), param("z", 0.0));
        point.pose.rotation =
            Eigen::Quaterniond(param("qw", 1.0), param("qx", 0.0), param("qy", 0.0), param("qz", 0.0));
    }

    const std::size_t num_points = board_config[board_config_field_name_].size();
    return std::to_string(num_points) + " " + reference_point_name_;
}

Eigen::Quaterniond Sensor::coordinateSystemRotationToVehicleCoordinates() const noexcept
{
    return Eigen::Quaterniond::Identity();
}

bool Sensor::useMeasurement(const BoardID& board_id,
                            const MeasurementIndex measurement_idx,
                            const MeasurementID measurement_id) const noexcept
{
    const std::string name = measurementName(board_id, measurement_idx, measurement_id);
    return !measurement_usage_.count(name) || measurement_usage_.at(name);
}

std::string Sensor::measurementName(const BoardID& board_id,
                                    const MeasurementIndex measurement_idx,
                                    const MeasurementID measurement_id) noexcept
{
    std::stringstream ss;
    ss << board_id << "_" << std::setw(3) << std::setfill('0') << measurement_idx << "_" << std::setw(2)
       << std::setfill('0') << measurement_id;
    return ss.str();
}

/// Logging
void Sensor::log(const LogLevel level, std::string category, std::string text) const noexcept
{
    if (!logger_)
    {
        return;
    }

    logger_(LogMessage{level, category, text});
}
