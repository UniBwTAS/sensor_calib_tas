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
#include <chrono>
#include <fstream>
#include <iomanip>
#include <sstream>

#include <opencv2/core.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <boost/archive/binary_iarchive.hpp>
#include <boost/archive/binary_oarchive.hpp>

#include "covariance.h"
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
    : reference_frame_id_(reference_frame_id), boards_(boards), config_boards_(boards_)
{
    sensors_.swap(sensors);
}

void SensorCalib::mergeConfigBoards() noexcept
{
    std::size_t num_added = 0;
    for (const auto& board_elem : config_boards_)
    {
        if (!boards_.count(board_elem.first))
        {
            boards_.emplace(board_elem.first, board_elem.second);
            num_added++;
        }
        else
        {
            boards_.at(board_elem.first).handheld_ = board_elem.second.handheld_;
        }
    }
    if (num_added > 0)
    {
        log(LogLevel::Info,
            "IO",
            "Re-added " + std::to_string(num_added) + " boards from the board config after loading");
    }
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
    if (suppress_status_)
    {
        return;
    }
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

void SensorCalib::measure(const bool new_board_pose, const double now_sec, const bool handheld_only) noexcept
{
    log(LogLevel::Info, "Measurement", "Starting a new measurement process...");

    if (new_board_pose || num_board_poses_ == 0)
    {
        num_board_poses_++;
    }

    publishStatus("Collecting measurements");

    const MeasurementIndex shared_idx = num_board_poses_ - 1;
    bool got_any_measurement = false;
    for (auto& sensor_elem : sensors_)
    {
        got_any_measurement = sensor_elem.second->takeCurrentMeasurement(
                                  boards_, shared_idx, now_sec, config_.max_measurement_age) ||
                              got_any_measurement;
    }

    std::size_t num_splits = 0;
    splitHandheldMeasurements(shared_idx, num_splits);

    publishStatus("Idle");

    if (handheld_only)
    {
        discardSharedMeasurementAfterSplit(shared_idx, num_splits);
        return;
    }

    if (!got_any_measurement)
    {
        deleteLastMeasurement();
        return;
    }

    initBoardPoses();
}

void SensorCalib::splitHandheldMeasurements(const MeasurementIndex shared_idx, std::size_t& num_splits) noexcept
{
    for (auto& sensor_elem : sensors_)
    {
        for (auto& board_elem : boards_)
        {
            Board& board = board_elem.second;
            if (!board.handheld_)
            {
                continue;
            }

            const MeasurementIndex split_idx = num_board_poses_;
            if (!sensor_elem.second->splitLastMeasurement(shared_idx, board_elem.first, split_idx))
            {
                continue;
            }
            num_board_poses_++;
            num_splits++;
            handheld_snapshot_counts_[sensor_elem.first]++;

            for (auto& other_elem : sensors_)
            {
                if (other_elem.first != sensor_elem.first)
                {
                    other_elem.second->appendEmptyMeasurements(split_idx, 1);
                }
            }

            const std::optional<Pose> pose =
                sensor_elem.second->getBoardPoseFromLastMeasurement(board_elem.first, board.config_);
            board.poses_[split_idx] = pose ? convertToReferenceFrame(*pose, sensor_elem.first) : Pose();
            board.initial_poses_[split_idx] = board.poses_.at(split_idx);
            if (!pose)
            {
                log(LogLevel::Warn,
                    "Measurement",
                    "Could not initialize the board pose of handheld snapshot " + timeIndexStr(split_idx));
            }

            log(LogLevel::Info,
                "Measurement",
                "Handheld snapshot of '" + board_elem.first + "' by '" + sensor_elem.first + "' as measurement " +
                    timeIndexStr(split_idx));
        }
    }
}

void SensorCalib::handleAutoMeasureTick(const double now_sec) noexcept
{
    if (!initialized_)
    {
        return;
    }

    const int num_before = num_board_poses_;
    suppress_status_ = true;
    measure(true, now_sec, true);
    suppress_status_ = false;
    if (num_board_poses_ == num_before)
    {
        publishStatus("Intrinsics auto-capture: waiting for handheld board detections");
        return;
    }

    invalidateUncertainties();
    board_poses_changed_ = true;
    measurements_changed_ = true;
    suppress_status_ = true;
    calibrate(false);
    suppress_status_ = false;

    std::size_t total_snapshots = 0;
    for (const auto& count_elem : handheld_snapshot_counts_)
    {
        total_snapshots += count_elem.second;
    }
    publishStatus("Intrinsics auto-capture: " + std::to_string(total_snapshots) + " handheld snapshots");
}

void SensorCalib::discardSharedMeasurementAfterSplit(const MeasurementIndex shared_idx,
                                                     const std::size_t num_splits) noexcept
{
    for (auto& sensor_elem : sensors_)
    {
        sensor_elem.second->eraseMeasurementIndex(shared_idx);
    }
    for (auto& board_elem : boards_)
    {
        board_elem.second.poses_.erase(shared_idx);
        board_elem.second.initial_poses_.erase(shared_idx);
    }
    if (num_splits == 0 && shared_idx == static_cast<MeasurementIndex>(num_board_poses_ - 1))
    {
        num_board_poses_--;
    }
}

void SensorCalib::deleteLastMeasurement() noexcept
{
    if (num_board_poses_ == 0)
    {
        return;
    }

    log(LogLevel::Warn, "Measurement", "Deleting last measurement");
    invalidateUncertainties();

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

bool SensorCalib::importSaved(SensorCalib other) noexcept
{
    if (num_board_poses_ == 0 && (reference_frame_id_.empty() || other.reference_frame_id_ == reference_frame_id_))
    {
        const Logger logger = logger_;
        const StatusReporter status_reporter = status_reporter_;
        const SensorCalibConfig config = config_;
        const bool initialized = initialized_;
        const std::string status_msg = status_msg_;
        std::map<BoardID, Board> config_boards = config_boards_;

        *this = std::move(other);
        logger_ = logger;
        status_reporter_ = status_reporter;
        config_ = config;
        initialized_ = initialized;
        status_msg_ = status_msg;
        config_boards_ = std::move(config_boards);
        mergeConfigBoards();
        intrinsics_changed_ = true;
        bindSensorLoggers();
        return true;
    }

    return mergeSaved(std::move(other));
}

bool SensorCalib::mergeSaved(SensorCalib other) noexcept
{
    if (other.reference_frame_id_ != reference_frame_id_ && !sensors_.count(other.reference_frame_id_))
    {
        publishStatus("Merging failed: reference frame '" + other.reference_frame_id_ +
                      "' is not a sensor of this session, load the main session first");
        return false;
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
            Image2D* current_camera = dynamic_cast<Image2D*>(&current_sensor);
            const Image2D* other_camera = dynamic_cast<const Image2D*>(other.sensors_.at(sensor_elem.first).get());
            if (current_camera != nullptr && other_camera != nullptr && other_camera->hasIntrinsics())
            {
                current_camera->initializeIntrinsics(other_camera->intrinsics_);
                intrinsics_changed_ = true;
                log(LogLevel::Info,
                    "Intrinsics",
                    "Initialized intrinsics for '" + sensor_elem.first + "' from the merged session");
            }
        }
        else
        {
            current_sensor.appendEmptyMeasurements(num_board_poses_, other.num_board_poses_);
        }
    }

    for (const auto& count_elem : other.handheld_snapshot_counts_)
    {
        handheld_snapshot_counts_[count_elem.first] += count_elem.second;
        intrinsics_changed_ = true;
    }

    num_board_poses_ += other.num_board_poses_;
    return true;
}

void SensorCalib::verify() noexcept
{
    const SensorCalibConfig original_config = config_;

    SensorCalibConfig verification_config = config_;
    verification_config.set_all_sensor_poses_constant = true;
    verification_config.set_all_board_poses_constant = false;
    verification_config.set_all_intrinsics_constant = true;

    setConfig(verification_config);
    calibrate(true);
    setConfig(original_config);

    calibrate(false);
}

void SensorCalib::handleMeasureRequest(const bool new_board_pose, const double now_sec) noexcept
{
    measure(new_board_pose, now_sec);
    invalidateUncertainties();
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
    invalidateUncertainties();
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
    invalidateUncertainties();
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

    invalidateUncertainties();
    sensors_.at(sensor_frame_id)->measurement_usage_[measurement_name] = use;
}

static std::string yamlDataLine(const std::vector<double>& values) noexcept
{
    std::ostringstream out;
    out << std::setprecision(17) << "  data: [";
    for (std::size_t i = 0; i < values.size(); i++)
        out << values[i] << (i + 1 < values.size() ? ", " : "");
    out << "]";
    return out.str();
}

bool SensorCalib::writeCameraInfoYaml(const std::string& directory) noexcept
{
    bool all_ok = true;
    std::size_t num_written = 0;
    for (const auto& sensor_elem : sensors_)
    {
        const Image2D* camera = dynamic_cast<const Image2D*>(sensor_elem.second.get());
        if (camera == nullptr || camera->yaml_file_.empty())
        {
            continue;
        }
        const CameraIntrinsics& intrinsics = camera->intrinsics_;
        if (intrinsics.img_width <= 0 || intrinsics.img_height <= 0)
        {
            log(LogLevel::Error, "IO", "Intrinsics of '" + sensor_elem.first + "' unknown, no yaml written");
            all_ok = false;
            continue;
        }
        const std::string& yaml_file = camera->yaml_file_;
        const std::string path =
            directory.empty() || yaml_file.front() == '/' ? yaml_file : directory + "/" + yaml_file;

        const Eigen::Matrix3d intrinsic_matrix = intrinsics.fullIntrinsicMatrix();
        const Eigen::Matrix<double, 3, 4> projection = intrinsics.fullProjectionMatrix();
        const int num_distortion = (camera->camera_model_ == "rational_polynomial" ? 8 : 5);
        const Eigen::Matrix<double, 3, 3, Eigen::RowMajor> intrinsic_row_major = intrinsic_matrix;
        const std::string camera_matrix_line =
            yamlDataLine(std::vector<double>(intrinsic_row_major.data(), intrinsic_row_major.data() + 9));
        const Eigen::Matrix<double, 3, 4, Eigen::RowMajor> projection_row_major = projection;
        const std::string projection_line =
            yamlDataLine(std::vector<double>(projection_row_major.data(), projection_row_major.data() + 12));
        const std::string distortion_line =
            yamlDataLine(std::vector<double>(intrinsics.d.data(), intrinsics.d.data() + num_distortion));
        const std::string model_line = "distortion_model: " + camera->camera_model_;
        const std::string cols_line = "  cols: " + std::to_string(num_distortion);

        std::vector<std::string> lines;
        std::ifstream in(path);
        std::string line;
        while (std::getline(in, line))
        {
            if (line.rfind("distortion_model:", 0) == 0)
            {
                lines.push_back(model_line);
                continue;
            }
            lines.push_back(line);
            const bool camera_matrix_block = line.rfind("camera_matrix:", 0) == 0;
            const bool distortion_block = line.rfind("distortion_coefficients:", 0) == 0;
            const bool projection_block = line.rfind("projection_matrix:", 0) == 0;
            if (!camera_matrix_block && !distortion_block && !projection_block)
            {
                continue;
            }
            while (std::getline(in, line))
            {
                if (line.rfind("  data:", 0) == 0)
                {
                    lines.push_back(camera_matrix_block ? camera_matrix_line
                                                        : distortion_block ? distortion_line : projection_line);
                    break;
                }
                lines.push_back(distortion_block && line.rfind("  cols:", 0) == 0 ? cols_line : line);
            }
        }
        in.close();

        if (lines.empty())
        {
            lines = {"image_width: " + std::to_string(static_cast<int>(intrinsics.full_width)),
                     "image_height: " + std::to_string(static_cast<int>(intrinsics.full_height)),
                     "camera_name: " + sensor_elem.first,
                     "camera_matrix:",
                     "  rows: 3",
                     "  cols: 3",
                     camera_matrix_line,
                     model_line,
                     "distortion_coefficients:",
                     "  rows: 1",
                     cols_line,
                     distortion_line,
                     "rectification_matrix:",
                     "  rows: 3",
                     "  cols: 3",
                     "  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]",
                     "projection_matrix:",
                     "  rows: 3",
                     "  cols: 4",
                     projection_line,
                     "roi:",
                     "  width: " + std::to_string(static_cast<int>(intrinsics.img_width)),
                     "  height: " + std::to_string(static_cast<int>(intrinsics.img_height)),
                     "  x_offset: " + std::to_string(static_cast<int>(intrinsics.roi_x_offset)),
                     "  y_offset: " + std::to_string(static_cast<int>(intrinsics.roi_y_offset)),
                     "  do_rectify: true"};
            log(LogLevel::Info, "IO", "'" + path + "' not found, creating it");
        }

        std::ofstream out(path);
        if (!out.good())
        {
            log(LogLevel::Error, "IO", "Cannot write '" + path + "'");
            all_ok = false;
            continue;
        }
        for (const std::string& out_line : lines)
            out << out_line << "\n";
        num_written++;
        log(LogLevel::Info, "IO", "Wrote '" + path + "'");
    }

    if (num_written == 0)
    {
        log(LogLevel::Warn, "IO", "No camera with a configured yaml_file and known intrinsics");
    }
    publishStatus(all_ok ? "Wrote camera_info yaml for " + std::to_string(num_written) + " cameras"
                         : "Writing camera_info yaml files failed");
    return all_ok;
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
        log(LogLevel::Warn,
            "Optimization",
            "Ignoring optimize-pose request '" + from_frame_id + "' -> '" + to_frame_id +
                "' (reference frame is '" + reference_frame_id_ + "')");
        return;
    }

    Sensor::OptimizePoseConfig& optimize_pose = sensors_.at(to_frame_id)->optimize_pose_;
    optimize_pose.optimize_translation_x = optimize_translation_x;
    optimize_pose.optimize_translation_y = optimize_translation_y;
    optimize_pose.optimize_translation_z = optimize_translation_z;
    optimize_pose.optimize_rotation = optimize_rotation;
    log(LogLevel::Info,
        "Optimization",
        "Optimize pose of '" + to_frame_id + "': t=[" + std::to_string(optimize_translation_x) + "," +
            std::to_string(optimize_translation_y) + "," + std::to_string(optimize_translation_z) +
            "], rot=" + std::to_string(optimize_rotation));
}

void SensorCalib::handleOptimizeIntrinsicsRequest(const FrameID& frame_id,
                                                  const std::string& camera_model,
                                                  const bool optimize_k,
                                                  const bool optimize_d) noexcept
{
    if (!sensors_.count(frame_id))
    {
        return;
    }

    Image2D* camera = dynamic_cast<Image2D*>(sensors_.at(frame_id).get());
    if (camera == nullptr)
    {
        return;
    }

    camera->applyIntrinsicsOptimizeRequest(camera_model, optimize_k, optimize_d);
    invalidateUncertainties();
}

void SensorCalib::handleResetIntrinsicsRequest(const FrameID& frame_id, const IntrinsicsResetMode mode) noexcept
{
    bool any_reset = false;
    for (auto& sensor_elem : sensors_)
    {
        if (!frame_id.empty() && frame_id != "all" && sensor_elem.first != frame_id)
        {
            continue;
        }
        if (Image2D* camera = dynamic_cast<Image2D*>(sensor_elem.second.get()))
        {
            any_reset |= camera->resetIntrinsics(mode);
        }
    }

    invalidateUncertainties();
    if (any_reset)
    {
        debug_view_changed_ = true;
        residuals_changed_ = true;
    }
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
        publishStatus("Loading '" + path + "' failed: cannot open file");
        return false;
    }

    try
    {
        boost::archive::binary_iarchive archive(input_stream);
        SensorCalib other_sensor_calib;
        archive >> other_sensor_calib;
        if (!importSaved(std::move(other_sensor_calib)))
        {
            return false;
        }
        sensor_poses_changed_ = true;
        board_poses_changed_ = true;
        measurements_changed_ = true;
        calibrate(false);
        publishStatus("Loaded '" + path + "', " + std::to_string(num_board_poses_) + " board poses");
        return true;
    }
    catch (const std::exception& exception)
    {
        log(LogLevel::Warn, "IO", "Exception loading file '" + path + "': " + std::string(exception.what()));
        publishStatus("Loading '" + path + "' failed: " + std::string(exception.what()));
        return false;
    }
}

/// Calibration

std::map<FrameID, MeasurementResidualBlocks> SensorCalib::buildProblem(ceres::Problem& optimization_problem,
                                                                       const bool solve) noexcept
{
    const std::function<bool(const Sensor&)> set_sensor_pose_constant = [this](const Sensor& sensor)
    { return config_.set_all_sensor_poses_constant || sensor.frame_id_ == reference_frame_id_; };

    for (auto& sensor_elem : sensors_)
    {
        sensor_elem.second->addParameterBlocks(optimization_problem,
                                               set_sensor_pose_constant(*sensor_elem.second),
                                               config_.set_all_intrinsics_constant);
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

    return measurement_residual_blocks;
}

// Connected components of the residual graph that contain no constant pose block are
// gauge-free: all their poses can be transformed rigidly without changing any residual.
// Returns the free sensor poses per unanchored component.
std::vector<std::set<FrameID>>
SensorCalib::unanchoredPoseComponents(ceres::Problem& optimization_problem) const noexcept
{
    std::map<const double*, const double*> parent;
    const std::function<const double*(const double*)> find_root = [&parent](const double* block) noexcept
    {
        if (!parent.count(block))
        {
            parent[block] = block;
        }
        const double* root = block;
        while (parent.at(root) != root)
        {
            root = parent.at(root);
        }
        while (parent.at(block) != root)
        {
            const double* next = parent.at(block);
            parent[block] = root;
            block = next;
        }
        return root;
    };

    std::vector<ceres::ResidualBlockId> residual_block_ids;
    optimization_problem.GetResidualBlocks(&residual_block_ids);
    std::vector<double*> residual_parameter_blocks;
    for (const ceres::ResidualBlockId& residual_block_id : residual_block_ids)
    {
        optimization_problem.GetParameterBlocksForResidualBlock(residual_block_id, &residual_parameter_blocks);
        for (std::size_t i = 1; i < residual_parameter_blocks.size(); i++)
        {
            parent[find_root(residual_parameter_blocks[i])] = find_root(residual_parameter_blocks[0]);
        }
    }

    std::set<const double*> anchored_roots;
    const auto mark_root_if_constant_pose = [&](const double* pose_block)
    {
        if (parent.count(pose_block) &&
            optimization_problem.IsParameterBlockConstant(const_cast<double*>(pose_block)))
        {
            anchored_roots.insert(find_root(pose_block));
        }
    };
    for (const auto& sensor_elem : sensors_)
    {
        mark_root_if_constant_pose(sensor_elem.second->pose_.translation.data());
        mark_root_if_constant_pose(sensor_elem.second->pose_.rotation.coeffs().data());
    }
    for (const auto& board_elem : boards_)
    {
        for (const auto& pose_elem : board_elem.second.poses_)
        {
            mark_root_if_constant_pose(pose_elem.second.translation.data());
            mark_root_if_constant_pose(pose_elem.second.rotation.coeffs().data());
        }
    }

    std::map<const double*, std::set<FrameID>> unanchored_component_sensors;
    for (const auto& sensor_elem : sensors_)
    {
        const auto collect_if_free = [&](const double* pose_block)
        {
            if (parent.count(pose_block) &&
                !optimization_problem.IsParameterBlockConstant(const_cast<double*>(pose_block)))
            {
                const double* root = find_root(pose_block);
                if (!anchored_roots.count(root))
                {
                    unanchored_component_sensors[root].insert(sensor_elem.first);
                }
            }
        };
        collect_if_free(sensor_elem.second->pose_.translation.data());
        collect_if_free(sensor_elem.second->pose_.rotation.coeffs().data());
    }

    std::vector<std::set<FrameID>> components;
    for (auto& component_elem : unanchored_component_sensors)
    {
        components.push_back(std::move(component_elem.second));
    }
    return components;
}

void SensorCalib::computeUncertainties(ceres::Problem& optimization_problem) noexcept
{
    log(LogLevel::Info, "Optimization", "Computing uncertainties...");
    publishStatus("Computing uncertainties...");

    std::vector<double*> temporarily_fixed;
    const auto fix_block = [&](double* parameter_block)
    {
        if (optimization_problem.HasParameterBlock(parameter_block) &&
            !optimization_problem.IsParameterBlockConstant(parameter_block))
        {
            optimization_problem.SetParameterBlockConstant(parameter_block);
            temporarily_fixed.push_back(parameter_block);
        }
    };
    const auto fix_block_if_unobserved = [&](double* parameter_block)
    {
        if (!optimization_problem.HasParameterBlock(parameter_block) ||
            optimization_problem.IsParameterBlockConstant(parameter_block))
        {
            return;
        }
        std::vector<ceres::ResidualBlockId> residual_blocks;
        optimization_problem.GetResidualBlocksForParameterBlock(parameter_block, &residual_blocks);
        if (residual_blocks.empty())
        {
            fix_block(parameter_block);
        }
    };

    for (auto& sensor_elem : sensors_)
    {
        Sensor& sensor = *sensor_elem.second;
        fix_block_if_unobserved(sensor.pose_.translation.data());
        fix_block_if_unobserved(sensor.pose_.rotation.coeffs().data());
        if (Image2D* camera = dynamic_cast<Image2D*>(&sensor))
        {
            fix_block_if_unobserved(const_cast<double*>(camera->intrinsics_.k.data()));
            fix_block_if_unobserved(const_cast<double*>(camera->intrinsics_.d.data()));
        }
    }

    const auto restore_blocks = [&]()
    {
        for (double* parameter_block : temporarily_fixed)
        {
            optimization_problem.SetParameterBlockVariable(parameter_block);
        }
    };

    for (const std::set<FrameID>& component_sensors : unanchoredPoseComponents(optimization_problem))
    {
        if (component_sensors.size() == 1)
        {
            const FrameID& frame_id = *component_sensors.begin();
            Sensor& sensor = *sensors_.at(frame_id);
            fix_block(sensor.pose_.translation.data());
            fix_block(sensor.pose_.rotation.coeffs().data());
            log(LogLevel::Info,
                "Optimization",
                "Holding the pose of '" + frame_id +
                    "' constant for the uncertainty computation: it is not connected to the reference sensor");
        }
        else if (component_sensors.size() > 1)
        {
            std::string sensor_names;
            for (const FrameID& frame_id : component_sensors)
            {
                sensor_names += (sensor_names.empty() ? "" : ", ") + frame_id;
            }
            restore_blocks();
            log(LogLevel::Warn,
                "Optimization",
                "Uncertainty computation failed: the sensors " + sensor_names +
                    " are connected to each other but not to the reference sensor. Disable pose "
                    "optimization for one of them to define a local reference and retry.");
            publishStatus("Uncertainties failed: " + sensor_names +
                          " not connected to the reference sensor, disable pose optimization for "
                          "one of them and retry");
            return;
        }
    }

    bool any_variable_block = false;
    const auto check_variable = [&](const double* parameter_block)
    {
        if (optimization_problem.HasParameterBlock(parameter_block) &&
            !optimization_problem.IsParameterBlockConstant(const_cast<double*>(parameter_block)))
        {
            any_variable_block = true;
        }
    };
    for (auto& sensor_elem : sensors_)
    {
        Sensor& sensor = *sensor_elem.second;
        check_variable(sensor.pose_.translation.data());
        check_variable(sensor.pose_.rotation.coeffs().data());
        if (const Image2D* camera = dynamic_cast<const Image2D*>(&sensor))
        {
            check_variable(camera->intrinsics_.k.data());
            check_variable(camera->intrinsics_.d.data());
        }
    }

    if (!any_variable_block)
    {
        restore_blocks();
        log(LogLevel::Warn, "Optimization", "No variable parameter blocks, skipping uncertainty computation");
        publishStatus("Idle");
        return;
    }

    const std::chrono::steady_clock::time_point start_time = std::chrono::steady_clock::now();
    NormalEquationsCovariance covariance;
    const bool computed = covariance.compute(optimization_problem);
    if (computed)
    {
        for (auto& sensor_elem : sensors_)
        {
            sensor_elem.second->extractUncertainties(covariance, optimization_problem);
        }
    }
    const double duration_sec =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
    restore_blocks();

    if (!computed)
    {
        log(LogLevel::Warn,
            "Optimization",
            "Uncertainty computation failed: the problem is rank deficient. Some parameters are "
            "unobservable, e.g. the pose of a camera that is only observed via handheld boards. "
            "Disable optimization of the unobservable sensor poses or intrinsics and retry.");
        publishStatus("Uncertainties failed: disable optimization of the unobservable sensor poses "
                      "or intrinsics and retry");
        return;
    }

    sensor_poses_changed_ = true;
    intrinsics_changed_ = true;

    std::ostringstream done_stream;
    done_stream << "Uncertainty computation done (" << std::fixed << std::setprecision(1) << duration_sec
                << " s)";
    log(LogLevel::Info, "Optimization", done_stream.str());
    for (const auto& sensor_elem : sensors_)
    {
        const Sensor& sensor = *sensor_elem.second;
        std::ostringstream sigma_stream;
        sigma_stream << std::setprecision(4) << "Sigmas '" << sensor_elem.first << "': pose [";
        for (std::size_t i = 0; i < sensor.pose_sigma_.size(); i++)
        {
            sigma_stream << (i > 0 ? " " : "") << sensor.pose_sigma_[i];
        }
        sigma_stream << "]";
        if (const Image2D* camera = dynamic_cast<const Image2D*>(&sensor))
        {
            const CameraIntrinsicsStateData state = camera->intrinsicsState();
            sigma_stream << " k [";
            for (std::size_t i = 0; i < state.sigma_k.size(); i++)
            {
                sigma_stream << (i > 0 ? " " : "") << state.sigma_k[i];
            }
            sigma_stream << "] d [";
            for (std::size_t i = 0; i < state.sigma_d.size(); i++)
            {
                sigma_stream << (i > 0 ? " " : "") << state.sigma_d[i];
            }
            sigma_stream << "]";
        }
        log(LogLevel::Info, "Optimization", sigma_stream.str());
    }
    publishStatus("Idle");
}

void SensorCalib::clearUncertainties() noexcept
{
    for (auto& sensor_elem : sensors_)
    {
        sensor_elem.second->clearUncertainties();
    }
}

void SensorCalib::invalidateUncertainties() noexcept
{
    clearUncertainties();
    sensor_poses_changed_ = true;
    intrinsics_changed_ = true;
}

void SensorCalib::handleComputeUncertaintiesRequest() noexcept
{
    if (!initialized_)
    {
        return;
    }

    ceres::Problem optimization_problem;
    buildProblem(optimization_problem, true);
    computeUncertainties(optimization_problem);
}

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
    std::map<FrameID, MeasurementResidualBlocks> measurement_residual_blocks =
        buildProblem(optimization_problem, solve);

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
        clearUncertainties();
        intrinsics_changed_ = true;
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
    intrinsics_changed_ = true;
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

    if (intrinsics_changed_)
    {
        data.publish_intrinsics = true;
        for (const auto& sensor_elem : sensors_)
        {
            if (const Image2D* camera = dynamic_cast<const Image2D*>(sensor_elem.second.get()))
            {
                CameraIntrinsicsStateData state = camera->intrinsicsState();
                if (handheld_snapshot_counts_.count(sensor_elem.first))
                {
                    state.num_handheld_snapshots = handheld_snapshot_counts_.at(sensor_elem.first);
                }
                data.intrinsics_states.push_back(state);
            }
        }
        intrinsics_changed_ = false;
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
