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

#include "cartesian_3d.h"

class Cartesian3DCostFunctor
{
  public:
    using CostFunction = ceres::AutoDiffCostFunction<Cartesian3DCostFunctor, 3, 3, 4, 3, 4>;

    Cartesian3DCostFunctor(const CartesianCoordinate& board_to_reference_point,
                           const CartesianCoordinate& measured_position,
                           const CartesianCoordinate sigma)
        : board_to_reference_point_(board_to_reference_point),
          measured_reference_point_position_(measured_position),
          sigma_(sigma)
    {
    }

    template<typename T>
    bool operator()(const T* const ref_to_board_translation_raw,
                    const T* const ref_to_board_quaternion_raw,
                    const T* const ref_to_sensor_translation_raw,
                    const T* const ref_to_sensor_quaternion_raw,
                    T* residuals) const noexcept
    {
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

        const CartesianCoordinate board_point_position = board_to_reference_point_;
        const Vector3 predicted_sensor_point = sensor_from_ref * ref_from_board * board_point_position.cast<T>();

        residuals[0] = (predicted_sensor_point.x() - static_cast<T>(measured_reference_point_position_.x())) *
                       static_cast<T>(1.0 / sigma_.x());
        residuals[1] = (predicted_sensor_point.y() - static_cast<T>(measured_reference_point_position_.y())) *
                       static_cast<T>(1.0 / sigma_.y());
        residuals[2] = (predicted_sensor_point.z() - static_cast<T>(measured_reference_point_position_.z())) *
                       static_cast<T>(1.0 / sigma_.z());

        return true;
    }

    const CartesianCoordinate board_to_reference_point_;
    const CartesianCoordinate measured_reference_point_position_;
    const CartesianCoordinate sigma_;
};

Cartesian3D::Cartesian3D(FrameID frame_id,
                         CartesianCoordinate sigma_meter,
                         std::string board_config_field_name,
                         std::string reference_point_name,
                         const VisualizationMarkerType visualization_type)
    : TypedSensor<Cartesian3DMeasurement, Cartesian3DDetections>(
          frame_id, board_config_field_name, reference_point_name, visualization_type),
      sigma_meter_(sigma_meter)
{
}

Cartesian3D::Cartesian3D(const SensorConfigData& config, const Logger& logger, const SensorType& sensor_type)
    : TypedSensor<Cartesian3DMeasurement, Cartesian3DDetections>(config.frame_id,
                                                                 sensor_type.board_config_field_name,
                                                                 sensor_type.reference_point_name,
                                                                 sensor_type.visualization_type)
{
    const std::function<double(const std::string&, double)> param =
        [&](const std::string& name, const double default_val)
    { return config.numeric_params.count(name) ? config.numeric_params.at(name) : default_val; };

    const double sigma_x{param("sigma_x", 0.01)};
    const double sigma_y{param("sigma_y", sigma_x)};
    const double sigma_z{param("sigma_z", sigma_x)};
    sigma_meter_ = {sigma_x, sigma_y, sigma_z};

    if (!config.numeric_params.count("sigma_x") || !config.numeric_params.count("sigma_y") ||
        !config.numeric_params.count("sigma_z"))
    {
        if (logger)
        {
            logger(LogMessage{LogLevel::Warn,
                              "Config",
                              "Using default measurement uncertainty for " + sensor_type.sensor_name + " '" +
                                  config.frame_id + "' due to missing parameter 'sigma_x' or 'sigma_y' or 'sigma_z'"});
        }
    }
}

std::optional<Pose> Cartesian3D::getBoardPoseFromLastMeasurement(const BoardID& board_id,
                                                                 const BoardConfig& board_config) const noexcept
{
    const Cartesian3DBoardMeasurement& measurement = measurements_.rbegin()->second.back().detections.at(board_id);

    Pose identity;
    Pose sensor_to_board;

    ceres::Problem optimization_problem;

    for (const auto& point_measurement_elem : measurement)
    {
        const BoardPointID& point_id = point_measurement_elem.first;
        const CartesianCoordinate& point_measurement = point_measurement_elem.second;

        optimization_problem.AddResidualBlock(
            new Cartesian3DCostFunctor::CostFunction(
                new Cartesian3DCostFunctor(board_config.at(board_config_field_name_).at(point_id).pose.translation,
                                           point_measurement,
                                           sigma_meter_)),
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

MeasurementResidualBlocks Cartesian3D::addResidualBlocks(ceres::Problem& optimization_problem,
                                                         std::map<BoardID, Board>& boards,
                                                         const bool solve) noexcept
{
    MeasurementResidualBlocks board_residual_block_ids;

    for (const auto& measurements_for_measidx_elem : measurements_)
    {
        const MeasurementIndex meas_idx = measurements_for_measidx_elem.first;
        const std::vector<Cartesian3DMeasurement>& measurements_for_measidx = measurements_for_measidx_elem.second;

        std::vector<BoardResidualBlockIDs>& board_residual_block_ids_for_measidx = board_residual_block_ids[meas_idx];
        board_residual_block_ids_for_measidx.resize(measurements_for_measidx.size());

        for (std::size_t id = 0; id < measurements_for_measidx.size(); ++id)
        {
            const Cartesian3DMeasurement& measurement_for_measidx = measurements_for_measidx[id];

            for (const auto& measurement_for_measidx_for_board_elem : measurement_for_measidx.detections)
            {
                const BoardID& board_id = measurement_for_measidx_for_board_elem.first;
                const Cartesian3DBoardMeasurement& board_measurement = measurement_for_measidx_for_board_elem.second;

                if (solve && !useMeasurement(board_id, meas_idx, id))
                    continue;

                for (const auto& point_measurement_elem : board_measurement)
                {
                    const BoardPointID& point_id = point_measurement_elem.first;
                    const CartesianCoordinate& point_measurement = point_measurement_elem.second;

                    const ceres::ResidualBlockId residual_block_id = optimization_problem.AddResidualBlock(
                        new Cartesian3DCostFunctor::CostFunction(new Cartesian3DCostFunctor(
                            boards.at(board_id).config_.at(board_config_field_name_).at(point_id).pose.translation,
                            point_measurement,
                            sigma_meter_)),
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

SensorResidualData Cartesian3D::evaluateResiduals(ceres::Problem& optimization_problem,
                                                  const MeasurementResidualBlocks& measurement_residual_blocks,
                                                  const std::map<BoardID, Board>& /*boards*/) const noexcept
{
    ceres::Problem::EvaluateOptions eval_options;
    eval_options.apply_loss_function = false;

    double cost;
    std::vector<double> residuals;
    std::map<BoardID, Eigen::VectorXd> board_residuals;
    SensorResidualData sensor_residual_data;

    for (const auto& board_residual_blocks_for_measidx_elem : measurement_residual_blocks)
    {
        const MeasurementIndex meas_idx = board_residual_blocks_for_measidx_elem.first;
        const std::vector<BoardResidualBlockIDs>& board_residual_blocks_for_measidx =
            board_residual_blocks_for_measidx_elem.second;

        for (std::size_t id = 0; id < board_residual_blocks_for_measidx.size(); ++id)
        {
            for (const auto& board_residual_blocks_elem : board_residual_blocks_for_measidx[id])
            {
                const BoardID& board_id = board_residual_blocks_elem.first;
                const std::vector<ceres::ResidualBlockId>& residual_block_ids = board_residual_blocks_elem.second;

                eval_options.residual_blocks = residual_block_ids;
                optimization_problem.Evaluate(eval_options, &cost, &residuals, nullptr, nullptr);

                Eigen::VectorXd r(residual_block_ids.size());
                const CartesianCoordinate& sigma = sigma_meter_;

                for (std::size_t i = 0; i < residual_block_ids.size(); ++i)
                {
                    r(i) = std::sqrt(std::pow(residuals[i * 3 + 0] * sigma.x(), 2) +
                                     std::pow(residuals[i * 3 + 1] * sigma.y(), 2) +
                                     std::pow(residuals[i * 3 + 2] * sigma.z(), 2));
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

// BOOST_CLASS_EXPORT_IMPLEMENT(Cartesian3D) is emitted in sensor_calib.cpp to keep the
// static guid_initializer in the same translation unit as loadFromFile.
template class TypedSensor<Cartesian3DMeasurement, Cartesian3DDetections>;
