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
#include <fstream>
#include <iomanip>
#include <sstream>

#include <opencv2/core.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <boost/archive/binary_iarchive.hpp>
#include <boost/archive/binary_oarchive.hpp>

#include "sensor_calib.h"
#include "sensors/cartesian_3d.h"
#include "sensors/image_2d.h"
#include "sensors/polar_3d.h"

// Re-emit polymorphic class registrations in the translation unit that hosts
// loadFromFile, so the static guid_initializer is guaranteed to be linked into
// the shared library and active at archive deserialization time.
BOOST_CLASS_EXPORT_IMPLEMENT(Cartesian3D)
BOOST_CLASS_EXPORT_IMPLEMENT(Image2D)
BOOST_CLASS_EXPORT_IMPLEMENT(Polar3D)

SensorCalib::SensorCalib(FrameID reference_frame_id,
                         std::map<FrameID, std::unique_ptr<Sensor>>& sensors,
                         std::map<BoardID, Board>& boards)
    : reference_frame_id_(reference_frame_id), boards_(boards)
{
    sensors_.swap(sensors);
}

void SensorCalib::setLogger(Logger logger) noexcept
{
    logger_ = logger;
    bindSensorLoggers();
}

void SensorCalib::setConfig(const SensorCalibConfig& config) noexcept
{
    const bool solver_relevant_changed =
        config.max_measurement_age != config_.max_measurement_age ||
        config.use_optimized_sensor_pose_for_board_init != config_.use_optimized_sensor_pose_for_board_init ||
        config.set_all_board_poses_constant != config_.set_all_board_poses_constant ||
        config.set_all_sensor_poses_constant != config_.set_all_sensor_poses_constant ||
        config.max_solver_time != config_.max_solver_time;

    config_ = config;
    debug_view_changed_ = true;

    if (initialized_ && solver_relevant_changed)
    {
        calibrate(false);
    }
}

void SensorCalib::bindSensorLoggers() noexcept
{
    for (auto& sensor_elem : sensors_)
    {
        sensor_elem.second->setLogger(logger_);
    }
}

void SensorCalib::log(LogLevel level, std::string category, std::string text) const noexcept
{
    if (logger_)
    {
        logger_(LogMessage{level, category, text});
    }
}

void SensorCalib::publishStatus(const std::string& status) noexcept
{
    status_msg_ = status;
    if (status_reporter_)
    {
        status_reporter_(status);
    }
}

/// Init

std::map<BoardID, Board>
SensorCalib::buildBoardsFromDescriptions(const std::vector<BoardDescriptionData>& boards,
                                         const std::map<FrameID, std::unique_ptr<Sensor>>& sensors,
                                         const Logger& logger) noexcept
{
    std::map<BoardID, Board> loaded_boards;
    for (const BoardDescriptionData& description : boards)
    {
        loaded_boards.try_emplace(description.name, description, sensors, logger);
    }
    return loaded_boards;
}

void SensorCalib::initialize() noexcept
{
    publishStatus("Init...");
    initSensorPoses();
    publishStatus("Idle");
    initialized_ = true;
    calibrate(false);
}

void SensorCalib::initSensorPoses() noexcept
{
    log(LogLevel::Info, "Initialization", "Initializing sensor poses...");
    publishStatus("Initializing sensor poses...");

    for (const auto& sensor_elem : sensors_)
    {
        const FrameID& frame_id = sensor_elem.first;
        log(LogLevel::Debug, "Initialization", "Init sensor pose for '" + frame_id + "'");
        if (pose_provider_)
        {
            sensor_elem.second->pose_ = pose_provider_(reference_frame_id_, frame_id);
        }
        sensor_elem.second->initial_pose_ = sensor_elem.second->pose_;
    }

    publishStatus("Idle");
}

void SensorCalib::initBoardPoses() noexcept
{
    log(LogLevel::Info, "Initialization", "Initializing board poses...");
    publishStatus("Initializing board poses...");

    std::map<BoardID, bool> board_initialized;
    struct CandidateSensor
    {
        FrameID frame_id;
        std::size_t num_detections;
    };
    std::map<BoardID, std::multimap<std::size_t, CandidateSensor>> measurements_for_new_board;

    for (const auto& sensor_elem : sensors_)
    {
        const FrameID& frame_id = sensor_elem.first;
        const Sensor& sensor = *sensor_elem.second;
        const std::map<BoardID, std::size_t> detection_counts = sensor.lastMeasurementDetectionCounts();
        for (const auto& detection_count_elem : detection_counts)
        {
            const BoardID& board_id = detection_count_elem.first;
            const std::size_t num_detections = detection_count_elem.second;
            board_initialized[board_id] = boards_.at(board_id).poses_.count(num_board_poses_ - 1);

            if (!board_initialized.at(board_id))
            {
                const std::size_t priority =
                    frame_id == reference_frame_id_ ? std::numeric_limits<std::size_t>::max() : num_detections;
                measurements_for_new_board[board_id].insert(
                    std::make_pair(priority, CandidateSensor{frame_id, num_detections}));
            }
        }
    }

    for (const auto& measurements_for_board_elem : measurements_for_new_board)
    {
        const BoardID& board_id = measurements_for_board_elem.first;
        const std::multimap<std::size_t, CandidateSensor>& candidates = measurements_for_board_elem.second;

        for (std::multimap<std::size_t, CandidateSensor>::const_reverse_iterator it = candidates.rbegin();
             it != candidates.rend() && !board_initialized.at(board_id);
             ++it)
        {
            const FrameID& frame_id = it->second.frame_id;
            const std::size_t num_measurements = it->second.num_detections;
            const Sensor& candidate_sensor = *sensors_.at(frame_id);
            const std::optional<Pose> pose =
                candidate_sensor.getBoardPoseFromLastMeasurement(board_id, boards_.at(board_id).config_);

            if (pose)
            {
                boards_.at(board_id).poses_[num_board_poses_ - 1] = convertToReferenceFrame(*pose, frame_id);
                board_initialized.at(board_id) = true;
                boards_.at(board_id).initial_poses_[num_board_poses_ - 1] =
                    boards_.at(board_id).poses_.at(num_board_poses_ - 1);

                log(LogLevel::Info,
                    "Initialization",
                    "Initialized pose for board '" + board_id + "' by " + std::to_string(num_measurements) +
                        " reference points detected in frame '" + frame_id + "'");
            }
            else
            {
                log(LogLevel::Info,
                    "Initialization",
                    "Failed to initialize pose for board '" + board_id + "' by " + std::to_string(num_measurements) +
                        " reference points detected in frame '" + frame_id + "'");
            }
        }
    }

    for (const auto& board_initialized_elem : board_initialized)
    {
        if (!board_initialized_elem.second)
        {
            const BoardID& board_id = board_initialized_elem.first;
            log(LogLevel::Warn,
                "Initialization",
                "Could not initialize pose for board '" + board_id + "', initializing to zero/identity");
            boards_.at(board_id).poses_[num_board_poses_ - 1] = Pose();
        }
    }

    publishStatus("Idle");
}

/// Inputs

void SensorCalib::measure(const bool new_board_pose, const double now_sec) noexcept
{
    log(LogLevel::Info, "Measurement", "Starting a new measurement process...");

    if (new_board_pose || num_board_poses_ == 0)
    {
        num_board_poses_++;
    }

    publishStatus("Collecting measurements");

    bool got_any_measurement = false;
    for (auto& sensor_elem : sensors_)
    {
        got_any_measurement = sensor_elem.second->takeCurrentMeasurement(
                                  boards_, num_board_poses_ - 1, now_sec, config_.max_measurement_age) ||
                              got_any_measurement;
    }

    publishStatus("Idle");

    if (!got_any_measurement)
    {
        deleteLastMeasurement();
        return;
    }

    initBoardPoses();
}

void SensorCalib::deleteLastMeasurement() noexcept
{
    if (num_board_poses_ == 0)
    {
        return;
    }

    log(LogLevel::Warn, "Measurement", "Deleting last measurement");

    const MeasurementIndex current_measurement_index = num_board_poses_ - 1;
    std::size_t measurements_for_measurement_index = 0;

    for (auto& sensor_elem : sensors_)
    {
        measurements_for_measurement_index = std::max(
            measurements_for_measurement_index, sensor_elem.second->popLastMeasurement(current_measurement_index));
    }

    if (measurements_for_measurement_index > 0)
    {
        return;
    }

    for (auto& sensor_elem : sensors_)
    {
        sensor_elem.second->eraseMeasurementIndex(current_measurement_index);
    }

    for (auto& board_elem : boards_)
    {
        board_elem.second.eraseMeasurementIndex(current_measurement_index);
    }

    num_board_poses_--;
}

void SensorCalib::importSaved(SensorCalib other) noexcept
{
    if (num_board_poses_ == 0)
    {
        const Logger logger = logger_;
        const StatusReporter status_reporter = status_reporter_;
        const SensorCalibConfig config = config_;
        const bool initialized = initialized_;
        const std::string status_msg = status_msg_;

        *this = std::move(other);
        logger_ = logger;
        status_reporter_ = status_reporter;
        config_ = config;
        initialized_ = initialized;
        status_msg_ = status_msg;
        bindSensorLoggers();
        return;
    }

    const std::function<void(const std::map<MeasurementIndex, Pose>&, std::map<MeasurementIndex, Pose>&)>
        copy_pose_map =
            [&](const std::map<MeasurementIndex, Pose>& pose_map, std::map<MeasurementIndex, Pose>& target_pose_map)
    {
        for (const auto& pose_map_elem : pose_map)
        {
            const MeasurementIndex meas_idx = pose_map_elem.first;
            const Pose& pose = pose_map_elem.second;

            if (other.reference_frame_id_ == reference_frame_id_)
            {
                target_pose_map[meas_idx + num_board_poses_] = pose;
            }
            else
            {
                const Eigen::Isometry3d other_reference_from_board =
                    Eigen::Translation3d(pose.translation) * Eigen::Isometry3d(pose.rotation);

                const Eigen::Isometry3d reference_from_other_reference =
                    Eigen::Translation3d(sensors_.at(other.reference_frame_id_)->pose_.translation) *
                    Eigen::Isometry3d(sensors_.at(other.reference_frame_id_)->pose_.rotation);

                const Eigen::Isometry3d ref_from_board = reference_from_other_reference * other_reference_from_board;

                Pose ref_to_board;
                ref_to_board.translation = ref_from_board.translation();
                ref_to_board.rotation = ref_from_board.rotation();

                target_pose_map[meas_idx + num_board_poses_] = ref_to_board;
            }
        }
    };

    for (const auto& board_elem : other.boards_)
    {
        const BoardID& board_id = board_elem.first;
        if (!boards_.count(board_id))
        {
            boards_.emplace(board_id, Board(board_id, board_elem.second.config_));
        }
        Board& board = boards_.at(board_id);
        copy_pose_map(board_elem.second.poses_, board.poses_);
        copy_pose_map(board_elem.second.initial_poses_, board.initial_poses_);
    }

    for (auto& sensor_elem : sensors_)
    {
        Sensor& current_sensor = *sensor_elem.second;
        if (other.sensors_.count(sensor_elem.first))
        {
            current_sensor.mergeMeasurementsFrom(*other.sensors_.at(sensor_elem.first), num_board_poses_);
        }
        else
        {
            current_sensor.appendEmptyMeasurements(num_board_poses_, other.num_board_poses_);
        }
    }

    num_board_poses_ += other.num_board_poses_;
}

void SensorCalib::verify() noexcept
{
    const SensorCalibConfig original_config = config_;

    SensorCalibConfig verification_config = config_;
    verification_config.set_all_sensor_poses_constant = true;
    verification_config.set_all_board_poses_constant = false;

    setConfig(verification_config);
    calibrate(true);
    setConfig(original_config);

    calibrate(false);
}

void SensorCalib::handleMeasureRequest(const bool new_board_pose, const double now_sec) noexcept
{
    measure(new_board_pose, now_sec);
    board_poses_changed_ = true;
    measurements_changed_ = true;
    calibrate(false);
}

void SensorCalib::handleRemoveLastMeasurementRequest() noexcept
{
    deleteLastMeasurement();
    board_poses_changed_ = true;
    measurements_changed_ = true;
    calibrate(false);
}

void SensorCalib::handleSolveRequest() noexcept
{
    calibrate(true);
    sensor_poses_changed_ = true;
    board_poses_changed_ = true;
    calibrate(false);
}

void SensorCalib::handleVerifyRequest() noexcept
{
    board_poses_changed_ = true;
    verify();
}

void SensorCalib::handlePreviewRequest(const bool preview) noexcept
{
    preview_ = preview;
    preview_changed_ = true;
}

void SensorCalib::handleSensorPoseResetRequest(const FrameID& from_frame_id,
                                               const FrameID& to_frame_id,
                                               const PoseResetMode mode,
                                               const bool reset_translation_x,
                                               const bool reset_translation_y,
                                               const bool reset_translation_z,
                                               const bool reset_rotation) noexcept
{
    const auto apply_reset_pose = [&](Sensor& sensor, const Pose& reset_pose)
    {
        if (reset_translation_x)
            sensor.pose_.translation.x() = reset_pose.translation.x();
        if (reset_translation_y)
            sensor.pose_.translation.y() = reset_pose.translation.y();
        if (reset_translation_z)
            sensor.pose_.translation.z() = reset_pose.translation.z();
        if (reset_rotation)
            sensor.pose_.rotation = reset_pose.rotation;
    };

    if (from_frame_id.empty() && to_frame_id.empty())
    {
        log(LogLevel::Info, "Initialization", "Resetting sensor poses...");
        publishStatus("Resetting sensor poses...");
        for (auto& sensor_elem : sensors_)
        {
            Sensor& sensor = *sensor_elem.second;
            Pose reset_pose = sensor.initial_pose_;
            if (mode == PoseResetMode::Zero)
            {
                reset_pose = sensor.getZeroPose();
            }
            else if (mode == PoseResetMode::Current && pose_provider_)
            {
                reset_pose =
                    pose_provider_(from_frame_id.empty() ? reference_frame_id_ : from_frame_id, sensor.frame_id_);
            }
            apply_reset_pose(sensor, reset_pose);
        }
    }
    else
    {
        log(LogLevel::Debug, "Initialization", "Reset sensor pose for '" + to_frame_id + "'");
        publishStatus("Resetting sensor pose...");
        Sensor& sensor = *sensors_.at(to_frame_id);
        Pose reset_pose = sensor.initial_pose_;
        if (mode == PoseResetMode::Zero)
        {
            reset_pose = sensor.getZeroPose();
        }
        else if (mode == PoseResetMode::Current)
        {
            if (pose_provider_)
            {
                reset_pose = pose_provider_(from_frame_id, to_frame_id);
            }
        }
        apply_reset_pose(sensor, reset_pose);
    }

    publishStatus("Idle");
    sensor_poses_changed_ = true;
    calibrate(false);
}

void SensorCalib::handleBoardPoseResetRequest(const FrameID& from_frame_id, const FrameID& to_frame_id) noexcept
{
    if (from_frame_id.empty() && to_frame_id.empty())
    {
        for (auto& board_elem : boards_)
        {
            board_elem.second.poses_ = board_elem.second.initial_poses_;
        }
    }
    else
    {
        const BoardID board_id = to_frame_id.substr(0, to_frame_id.size() - 4);
        const MeasurementIndex meas_idx = std::stoi(to_frame_id.substr(to_frame_id.size() - 3, to_frame_id.size()));
        boards_.at(board_id).poses_[meas_idx] = boards_.at(board_id).initial_poses_.at(meas_idx);
    }

    board_poses_changed_ = true;
    calibrate(false);
}

void SensorCalib::handleMeasurementUsageRequest(const FrameID& sensor_frame_id,
                                                const std::string& measurement_name,
                                                const bool use) noexcept
{
    if (!sensors_.count(sensor_frame_id))
        return;

    sensors_.at(sensor_frame_id)->measurement_usage_[measurement_name] = use;
}

void SensorCalib::handleOptimizeSensorPoseRequest(const FrameID& from_frame_id,
                                                  const FrameID& to_frame_id,
                                                  const bool optimize_translation_x,
                                                  const bool optimize_translation_y,
                                                  const bool optimize_translation_z,
                                                  const bool optimize_rotation) noexcept
{
    if (from_frame_id != reference_frame_id_ || !sensors_.count(to_frame_id))
    {
        return;
    }

    Sensor::OptimizePoseConfig& optimize_pose = sensors_.at(to_frame_id)->optimize_pose_;
    optimize_pose.optimize_translation_x = optimize_translation_x;
    optimize_pose.optimize_translation_y = optimize_translation_y;
    optimize_pose.optimize_translation_z = optimize_translation_z;
    optimize_pose.optimize_rotation = optimize_rotation;
}

void SensorCalib::handleVisualizedMeasurementRequest(const int measurement_idx, const int measurement_id) noexcept
{
    config_.measurement_idx_to_debug = measurement_idx;
    config_.measurement_id_to_debug = measurement_id;
    debug_view_changed_ = true;
}

bool SensorCalib::saveToFile(const std::string& path) const noexcept
{
    log(LogLevel::Info, "IO", "Saving to file '" + path + "'");

    std::ofstream output_stream(path);
    if (!output_stream.good())
    {
        log(LogLevel::Warn, "IO", "Failed to open file '" + path + "' for writing");
        return false;
    }

    try
    {
        boost::archive::binary_oarchive archive(output_stream);
        archive << *this;
        return true;
    }
    catch (const std::exception& exception)
    {
        log(LogLevel::Warn, "IO", "Exception saving file '" + path + "': " + std::string(exception.what()));
        return false;
    }
}

bool SensorCalib::loadFromFile(const std::string& path) noexcept
{
    log(LogLevel::Info, "IO", "Loading from file '" + path + "'");

    std::ifstream input_stream(path);
    if (!input_stream.good())
    {
        log(LogLevel::Warn, "IO", "Failed to open file '" + path + "' for reading");
        return false;
    }

    try
    {
        boost::archive::binary_iarchive archive(input_stream);
        SensorCalib other_sensor_calib;
        archive >> other_sensor_calib;
        importSaved(std::move(other_sensor_calib));
        sensor_poses_changed_ = true;
        board_poses_changed_ = true;
        measurements_changed_ = true;
        calibrate(false);
        return true;
    }
    catch (const std::exception& exception)
    {
        log(LogLevel::Warn, "IO", "Exception loading file '" + path + "': " + std::string(exception.what()));
        return false;
    }
}

/// Calibration

void SensorCalib::calibrate(const bool solve) noexcept
{
    if (solve)
    {
        log(LogLevel::Info, "Optimization", "----------- calibrate() -----------");
        log(LogLevel::Info, "Optimization", "Building the optimization problem...");
    }
    if (!initialized_)
    {
        return;
    }

    ceres::Problem optimization_problem;
    const std::function<bool(const Sensor&)> set_sensor_pose_constant = [this](const Sensor& sensor)
    { return config_.set_all_sensor_poses_constant || sensor.frame_id_ == reference_frame_id_; };

    for (auto& sensor_elem : sensors_)
    {
        sensor_elem.second->addParameterBlocks(optimization_problem, set_sensor_pose_constant(*sensor_elem.second));
    }

    for (auto& board_elem : boards_)
    {
        board_elem.second.addParameterBlocks(optimization_problem, config_.set_all_board_poses_constant);
    }

    std::map<FrameID, MeasurementResidualBlocks> measurement_residual_blocks;
    for (auto& sensor_elem : sensors_)
    {
        measurement_residual_blocks[sensor_elem.first] =
            sensor_elem.second->addResidualBlocks(optimization_problem, boards_, solve);
    }

    if (solve)
    {
        log(LogLevel::Info, "Optimization", "Solving the optimization problem...");

        ceres::Solver::Options solve_options;
        solve_options.linear_solver_type = ceres::LinearSolverType::SPARSE_NORMAL_CHOLESKY;
        solve_options.num_threads = 1;
        solve_options.max_num_iterations = 1000;
        solve_options.max_solver_time_in_seconds = config_.max_solver_time;

        CeresIterationCallback iteration_callback{*this};
        solve_options.callbacks.push_back(&iteration_callback);
        solve_options.update_state_every_iteration = true;

        publishStatus("Starting optimization...");

        ceres::Solver::Summary summary;
        ceres::Solve(solve_options, &optimization_problem, &summary);
        log(LogLevel::Info,
            "Optimization",
            std::string(summary.BriefReport().c_str()) +
                ", Time: " + std::to_string(summary.total_time_in_seconds * 1000.0) + "ms");
        log(LogLevel::Debug, "Optimization", summary.FullReport());

        publishStatus("Optimization done: " +
                      std::string(summary.termination_type == ceres::CONVERGENCE ? "CONVERGENCE" : "NO_CONVERGENCE") +
                      ". Initial cost: " + std::to_string(summary.initial_cost) +
                      " => Final cost: " + std::to_string(summary.final_cost));
        return;
    }

    log(LogLevel::Info, "Optimization", "Calculating the residuals...");

    CalibrationResidualData calibration_residual_data;

    for (const auto& sensor_elem : sensors_)
    {
        const SensorResidualData residual_data = sensor_elem.second->evaluateResiduals(
            optimization_problem, measurement_residual_blocks.at(sensor_elem.first), boards_);
        for (const ResidualData& current_group : residual_data.current)
        {
            calibration_residual_data.current.push_back({sensor_elem.first, current_group});
        }
        for (const ResidualData& overall_group : residual_data.overall)
        {
            calibration_residual_data.overall.push_back({sensor_elem.first, overall_group});
        }
    }

    log(LogLevel::Info, "Optimization", "Idle");
    residual_data_ = calibration_residual_data;
    residuals_changed_ = true;
    return;
}

/// Outputs

std::vector<EstimatedPoseData> SensorCalib::sensorPoses(const bool initial) const noexcept
{
    std::vector<EstimatedPoseData> sensor_poses;
    for (const auto& sensor_elem : sensors_)
    {
        if (sensor_elem.first == reference_frame_id_)
        {
            continue;
        }

        sensor_poses.push_back(
            EstimatedPoseData{sensor_elem.first,
                              initial ? sensor_elem.second->initial_pose_ : sensor_elem.second->pose_,
                              initial ? sensor_elem.second->initial_pose_ : sensor_elem.second->pose_});
    }
    return sensor_poses;
}

void SensorCalib::republishResults() noexcept
{
    sensor_poses_changed_ = true;
    board_poses_changed_ = true;
    measurements_changed_ = true;
    residuals_changed_ = true;
    debug_view_changed_ = true;
}

SensorCalibPublishData SensorCalib::publishResults() noexcept
{
    static const VisualizationColor measurementColor{1.0, 1.0, 0.0, 1.0}; // yellow
    static const VisualizationColor predictionColor{0.0, 1.0, 0.0, 1.0};  // green
    static const VisualizationColor accumulatedColor{1.0, 1.0, 1.0, 1.0}; // white
    static const VisualizationColor errorColor{0.0, 0.0, 0.0, 1.0};       // black

    SensorCalibPublishData data;
    data.reference_frame_id = reference_frame_id_;
    data.status_msg = status_msg_;

    std::vector<EstimatedPoseData> board_estimated_poses;
    for (const auto& board_elem : boards_)
    {
        for (const auto& [measurement_idx, pose] : board_elem.second.poses_)
        {
            board_estimated_poses.push_back(
                EstimatedPoseData{board_elem.second.id_ + "_" + timeIndexStr(measurement_idx), pose, pose});
        }
    }
    std::vector<EstimatedPoseData> sensor_estimated_poses;
    if (sensors_.count(reference_frame_id_))
    {
        const Sensor& reference_sensor = *sensors_.at(reference_frame_id_);
        for (const auto& sensor_elem : sensors_)
        {
            if (const std::optional<EstimatedPoseData> estimated_pose =
                    sensor_elem.second->estimatedPose(reference_sensor))
            {
                sensor_estimated_poses.push_back(*estimated_pose);
            }
        }
    }
    if (debug_view_changed_ || residuals_changed_ || board_poses_changed_ || sensor_poses_changed_ ||
        preview_changed_ || measurements_changed_)
    {
        data.publish_debug_images = true;
        debug_view_changed_ = false;
    }
    std::vector<VisualizationMarker> measurement_markers;
    std::vector<VisualizationMarker> expected_markers;
    if (data.publish_debug_images)
    {
        for (const auto& sensor_elem : sensors_)
        {
            const std::vector<VisualizationMarker> sensor_measurement_markers =
                sensor_elem.second->measurementVisualizationMarkers(
                    boards_, config_.measurement_idx_to_debug, config_.measurement_id_to_debug, num_board_poses_);
            measurement_markers.insert(
                measurement_markers.end(), sensor_measurement_markers.begin(), sensor_measurement_markers.end());

            const std::vector<VisualizationMarker> sensor_expected_markers =
                sensor_elem.second->expectedVisualizationMarkers(boards_, config_.measurement_idx_to_debug);
            expected_markers.insert(
                expected_markers.end(), sensor_expected_markers.begin(), sensor_expected_markers.end());
        }
    }
    std::vector<DebugImageData> debug_images;
    if (data.publish_debug_images)
    {
        for (const auto& sensor_elem : sensors_)
        {
            if (const std::optional<DebugImageData> debug_image =
                    sensor_elem.second->debugImage(boards_,
                                                   config_.measurement_idx_to_debug,
                                                   config_.measurement_id_to_debug,
                                                   num_board_poses_,
                                                   config_.show_camera_image_in_debug_image,
                                                   config_.show_error_lines,
                                                   config_.show_pred_corner_points,
                                                   config_.show_measured_corner_points,
                                                   config_.show_all_measurements,
                                                   measurementColor,
                                                   predictionColor,
                                                   accumulatedColor,
                                                   errorColor))
            {
                debug_images.push_back(*debug_image);
            }
        }
    }
    std::vector<MeasurementIndexData> measurement_indices;
    for (const auto& sensor_elem : sensors_)
    {
        if (sensor_elem.second->hasMeasurements())
        {
            measurement_indices = sensor_elem.second->measurementIndices();
            break;
        }
    }

    if (residuals_changed_)
    {
        data.publish_residuals = true;
        data.residual_data = residual_data_;
        residuals_changed_ = false;
    }

    if (board_poses_changed_)
    {
        data.publish_board_poses = true;
        data.board_estimated_poses = board_estimated_poses;
        board_poses_changed_ = false;
    }

    if (preview_changed_ || sensor_poses_changed_)
    {
        data.publish_sensor_poses = true;
        data.sensor_estimated_poses = sensor_estimated_poses;

        if (sensor_poses_changed_)
        {
            for (const EstimatedPoseData& sensor_pose : sensorPoses(false))
            {
                EstimatedPoseData calibrated_pose = sensor_pose;
                calibrated_pose.child_frame_id += "_calibrated";
                data.tf_sensor_poses.push_back(calibrated_pose);
            }
        }

        if (preview_changed_)
        {
            const std::vector<EstimatedPoseData> sensor_poses = sensorPoses(!preview_);
            for (const EstimatedPoseData& sensor_pose : sensor_poses)
            {
                data.tf_sensor_poses.push_back(sensor_pose);
            }
            preview_changed_ = false;
        }
        else if (sensor_poses_changed_ && preview_)
        {
            for (const EstimatedPoseData& sensor_pose : sensorPoses(false))
            {
                data.tf_sensor_poses.push_back(sensor_pose);
            }
        }

        if (sensor_poses_changed_)
        {
            sensor_poses_changed_ = false;
        }
    }

    if (measurements_changed_)
    {
        data.publish_measurement_indices = true;
        data.measurement_indices = measurement_indices;
        measurements_changed_ = false;
    }

    data.measurement_markers = measurement_markers;
    for (VisualizationMarker& marker : data.measurement_markers)
        marker.color = measurementColor;
    data.expected_markers = expected_markers;
    for (VisualizationMarker& marker : data.expected_markers)
        marker.color = predictionColor;
    data.debug_images = debug_images;
    if (data.publish_debug_images && debug_images.empty())
    {
        debug_view_changed_ = true;
    }

    return data;
}

/// Helpers

std::string SensorCalib::timeIndexStr(const MeasurementIndex idx, const std::size_t id) const noexcept
{
    std::stringstream ss;
    ss << std::setw(3) << std::setfill('0') << idx;

    if (id != static_cast<std::size_t>(-1))
    {
        ss << "_" << std::setw(2) << std::setfill('0') << id;
    }

    return ss.str();
}

Pose SensorCalib::convertToReferenceFrame(const Pose& pose, const FrameID& sensor_frame_id) const noexcept
{
    const Eigen::Isometry3d pose_in_sensor = Eigen::Translation3d(pose.translation) * Eigen::Isometry3d(pose.rotation);

    const Sensor& sensor = *sensors_.at(sensor_frame_id);
    const Pose& sensor_pose = config_.use_optimized_sensor_pose_for_board_init ? sensor.pose_ : sensor.initial_pose_;

    const Eigen::Isometry3d reference_from_sensor =
        Eigen::Translation3d(sensor_pose.translation) * Eigen::Isometry3d(sensor_pose.rotation);

    const Eigen::Isometry3d ref_from_board = reference_from_sensor * pose_in_sensor;

    Pose ref_to_board;
    ref_to_board.translation = ref_from_board.translation();
    ref_to_board.rotation = ref_from_board.rotation();

    return ref_to_board;
}

ceres::CallbackReturnType CeresIterationCallback::operator()(const ceres::IterationSummary& summary)
{
    sensor_calib_.publishStatus("Optimizing... current iteration: " + std::to_string(summary.iteration) +
                                ", current cost: " + std::to_string(summary.cost));
    return ceres::SOLVER_CONTINUE;
}
