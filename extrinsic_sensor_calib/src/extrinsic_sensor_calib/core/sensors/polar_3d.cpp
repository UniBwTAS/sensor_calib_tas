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

#include "../boost_serialization.hpp"
#include "sensor_registry.h"

#include "polar_3d.h"

class Polar3DCostFunctor
{
  public:
    using CostFunction = ceres::AutoDiffCostFunction<Polar3DCostFunctor, 3, 3, 4, 3, 4>;

    Polar3DCostFunctor(const CartesianCoordinate& board_to_target,
                       const PolarCoordinate& detection,
                       const PolarCoordinate& sigma)
        : board_to_target_(board_to_target), detection_(detection), sigma_(sigma)
    {
    }

    template<typename T>
    bool operator()(const T* const ref_to_board_translation_raw,
                    const T* const ref_to_board_quaternion_raw,
                    const T* const ref_to_sensor_translation_raw,
                    const T* const ref_to_sensor_quaternion_raw,
                    T* residuals) const noexcept
    {
        using std::asin;
        using std::atan2;
        using std::sqrt;

        using Vector3 = Eigen::Matrix<T, 3, 1>;
        using Quaternion = Eigen::Quaternion<T>;
        using HTM = Eigen::Transform<T, 3, Eigen::Isometry>;

        const Vector3 ref_t_ref2board = Eigen::Map<const Vector3>(ref_to_board_translation_raw);
        const Vector3 ref_t_ref2sensor = Eigen::Map<const Vector3>(ref_to_sensor_translation_raw);

        const Quaternion ref_R_board = Eigen::Map<const Quaternion>(ref_to_board_quaternion_raw);
        const Quaternion ref_R_sensor = Eigen::Map<const Quaternion>(ref_to_sensor_quaternion_raw);

        const HTM ref_from_board = Eigen::Translation<T, 3>(ref_t_ref2board) * HTM(ref_R_board);
        const HTM ref_from_sensor = Eigen::Translation<T, 3>(ref_t_ref2sensor) * HTM(ref_R_sensor);
        const HTM sensor_from_ref = ref_from_sensor.inverse();

        const Vector3 predicted_sensor_point = sensor_from_ref * ref_from_board * board_to_target_.cast<T>();

        const T predicted_range = sqrt(predicted_sensor_point.x() * predicted_sensor_point.x() +
                                       predicted_sensor_point.y() * predicted_sensor_point.y() +
                                       predicted_sensor_point.z() * predicted_sensor_point.z());
        const T predicted_azimuth = atan2(predicted_sensor_point.y(), predicted_sensor_point.x());
        const T predicted_elevation = asin(predicted_sensor_point.z() / predicted_range);

        residuals[0] = (predicted_range - static_cast<T>(detection_.range)) * static_cast<T>(1.0 / sigma_.range);
        residuals[1] = (predicted_azimuth - static_cast<T>(detection_.azimuth)) *
                       static_cast<T>(1.0 / (sigma_.azimuth * M_PI / 180.0));
        residuals[2] = (predicted_elevation - static_cast<T>(detection_.elevation)) *
                       static_cast<T>(1.0 / (sigma_.elevation * M_PI / 180.0));

        return true;
    }

    const CartesianCoordinate board_to_target_;
    const PolarCoordinate detection_;
    const PolarCoordinate sigma_;
};

Polar3D::Polar3D(FrameID frame_id,
                 PolarCoordinate sigma_polar,
                 std::string board_config_field_name,
                 std::string reference_point_name,
                 const VisualizationMarkerType visualization_type)
    : TypedSensor<Polar3DMeasurement, Polar3DDetections>(
          frame_id, board_config_field_name, reference_point_name, visualization_type),
      sigma_polar_(sigma_polar)
{
}

Polar3D::Polar3D(const SensorConfigData& config, const Logger& logger, const SensorType& sensor_type)
    : TypedSensor<Polar3DMeasurement, Polar3DDetections>(config.frame_id,
                                                         sensor_type.board_config_field_name,
                                                         sensor_type.reference_point_name,
                                                         sensor_type.visualization_type)
{
    const std::function<double(const std::string&, double)> param =
        [&](const std::string& name, const double default_val)
    { return config.numeric_params.count(name) ? config.numeric_params.at(name) : default_val; };

    sigma_polar_ = {param("sigma_range", 0.1), param("sigma_azimuth", 0.5), param("sigma_elevation", 9.0)};

    if (!config.numeric_params.count("sigma_range") || !config.numeric_params.count("sigma_azimuth") ||
        !config.numeric_params.count("sigma_elevation"))
    {
        if (logger)
        {
            logger(LogMessage{LogLevel::Warn,
                              "Config",
                              "Using default measurement uncertainty for " + sensor_type.sensor_name + " '" +
                                  config.frame_id +
                                  "' due to missing parameters 'sigma_range', 'sigma_azimuth', 'sigma_elevation'"});
        }
    }
}

std::optional<Pose> Polar3D::getBoardPoseFromLastMeasurement(const BoardID& board_id,
                                                             const BoardConfig& board_config) const noexcept
{
    const Polar3DBoardMeasurement& measurement = measurements_.rbegin()->second.back().detections.at(board_id);

    Pose identity;
    Pose sensor_to_board;

    ceres::Problem optimization_problem;

    for (const auto& target_elem : measurement)
    {
        const BoardPointID& point_id = target_elem.first;
        const PolarCoordinate& point_measurement = target_elem.second;

        optimization_problem.AddResidualBlock(
            new Polar3DCostFunctor::CostFunction(
                new Polar3DCostFunctor(board_config.at(board_config_field_name_).at(point_id).pose.translation,
                                       point_measurement,
                                       sigma_polar_)),
            nullptr,
            sensor_to_board.translation.data(),
            sensor_to_board.rotation.coeffs().data(),
            identity.translation.data(),
            identity.rotation.coeffs().data());
    }

    optimization_problem.SetParameterBlockConstant(identity.translation.data());
    optimization_problem.SetParameterBlockConstant(identity.rotation.coeffs().data());
#if CERES_VERSION_MAJOR >= 2
    optimization_problem.SetManifold(sensor_to_board.rotation.coeffs().data(), new ceres::EigenQuaternionManifold());
#else
    optimization_problem.SetParameterization(sensor_to_board.rotation.coeffs().data(),
                                             new ceres::EigenQuaternionParameterization());
#endif

    ceres::Solver::Options solve_options;
    solve_options.linear_solver_type = ceres::LinearSolverType::SPARSE_NORMAL_CHOLESKY;
    solve_options.num_threads = 1;
    solve_options.max_num_iterations = 1000;
    solve_options.max_solver_time_in_seconds = 1.0;
    ceres::Solver::Summary summary;
    ceres::Solve(solve_options, &optimization_problem, &summary);

    const bool success = summary.IsSolutionUsable() && summary.final_cost < 1;
    return success ? std::optional<Pose>(sensor_to_board) : std::nullopt;
}

MeasurementResidualBlocks Polar3D::addResidualBlocks(ceres::Problem& optimization_problem,
                                                     std::map<BoardID, Board>& boards,
                                                     const bool solve) noexcept
{
    MeasurementResidualBlocks board_residual_block_ids;

    for (const auto& measurements_for_measidx_elem : measurements_)
    {
        const MeasurementIndex meas_idx = measurements_for_measidx_elem.first;
        const std::vector<Polar3DMeasurement>& measurements_for_measidx = measurements_for_measidx_elem.second;

        std::vector<BoardResidualBlockIDs>& board_residual_block_ids_for_measidx = board_residual_block_ids[meas_idx];
        board_residual_block_ids_for_measidx.resize(measurements_for_measidx.size());

        for (std::size_t id = 0; id < measurements_for_measidx.size(); ++id)
        {
            const Polar3DMeasurement& measurement_for_measidx = measurements_for_measidx[id];

            for (const auto& measurement_for_measidx_for_board_elem : measurement_for_measidx.detections)
            {
                const BoardID& board_id = measurement_for_measidx_for_board_elem.first;
                const Polar3DBoardMeasurement& board_measurement = measurement_for_measidx_for_board_elem.second;

                if (solve && !useMeasurement(board_id, meas_idx, id))
                    continue;

                for (const auto& target_elem : board_measurement)
                {
                    const BoardPointID& point_id = target_elem.first;
                    const PolarCoordinate& point_measurement = target_elem.second;

                    const ceres::ResidualBlockId residual_block_id = optimization_problem.AddResidualBlock(
                        new Polar3DCostFunctor::CostFunction(new Polar3DCostFunctor(
                            boards.at(board_id).config_.at(board_config_field_name_).at(point_id).pose.translation,
                            point_measurement,
                            sigma_polar_)),
                        nullptr,
                        boards.at(board_id).poses_.at(meas_idx).translation.data(),
                        boards.at(board_id).poses_.at(meas_idx).rotation.coeffs().data(),
                        pose_.translation.data(),
                        pose_.rotation.coeffs().data());

                    board_residual_block_ids_for_measidx[id][board_id].push_back(residual_block_id);
                }
            }
        }
    }

    return board_residual_block_ids;
}

SensorResidualData Polar3D::evaluateResiduals(ceres::Problem& /*optimization_problem*/,
                                              const MeasurementResidualBlocks& /*measurement_residual_blocks*/,
                                              const std::map<BoardID, Board>& boards) const noexcept
{
    std::map<BoardID, Eigen::VectorXd> board_residuals;
    SensorResidualData sensor_residual_data;

    for (const auto& measurements_for_measidx_elem : measurements_)
    {
        const MeasurementIndex meas_idx = measurements_for_measidx_elem.first;
        const std::vector<Polar3DMeasurement>& measurements_for_measidx = measurements_for_measidx_elem.second;

        for (std::size_t id = 0; id < measurements_for_measidx.size(); ++id)
        {
            const Polar3DMeasurement& measurement_for_measidx = measurements_for_measidx[id];

            for (const auto& measurement_for_board_elem : measurement_for_measidx.detections)
            {
                const BoardID& board_id = measurement_for_board_elem.first;
                const Polar3DBoardMeasurement& point_measurements = measurement_for_board_elem.second;

                Eigen::VectorXd r(point_measurements.size());
                int i = 0;
                for (const auto& point_measurement_elem : point_measurements)
                {
                    const BoardPointID& point_id = point_measurement_elem.first;
                    const PolarCoordinate& point_measurement = point_measurement_elem.second;

                    const Eigen::Isometry3d ref_from_board =
                        boards.at(board_id).poses_.at(meas_idx).transform().inverse();
                    const Eigen::Isometry3d ref_from_sensor = pose_.transform().inverse();
                    const Eigen::Isometry3d sensor_from_ref = ref_from_sensor.inverse();

                    const Eigen::Vector3d predicted_sensor_point =
                        sensor_from_ref * ref_from_board *
                        boards.at(board_id).config_.at(board_config_field_name_).at(point_id).pose.translation;

                    r(i++) = (predicted_sensor_point - point_measurement.cartesian()).norm();
                }

                sensor_residual_data.current.push_back(
                    ResidualData{measurementName(board_id, meas_idx, id), "cm", 100.0, r});
                if (!board_residuals.count(board_id))
                {
                    board_residuals[board_id] = Eigen::VectorXd(0);
                }

                const Eigen::VectorXd old = board_residuals[board_id];
                board_residuals[board_id].resize(old.size() + r.size());
                board_residuals[board_id] << old, r;
            }
        }
    }

    for (const auto& board_residuals_elem : board_residuals)
    {
        sensor_residual_data.overall.push_back(
            ResidualData{board_residuals_elem.first, "cm", 100.0, board_residuals_elem.second});
    }
    return sensor_residual_data;
}

// BOOST_CLASS_EXPORT_IMPLEMENT(Polar3D) is emitted in sensor_calib.cpp to keep the
// static guid_initializer in the same translation unit as loadFromFile.
template class TypedSensor<Polar3DMeasurement, Polar3DDetections>;
