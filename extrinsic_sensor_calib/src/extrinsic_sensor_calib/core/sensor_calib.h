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

#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <ceres/ceres.h>
#include <boost/serialization/map.hpp>
#include <boost/serialization/split_member.hpp>
#include <boost/serialization/string.hpp>
#include <boost/serialization/unique_ptr.hpp>
#include <boost/serialization/vector.hpp>
#include <boost/serialization/version.hpp>

#include "board.h"
#include "boost_serialization.hpp"
#include "sensors/sensor.h"
#include "sensors/sensor_registry.h"
#include "types.h"

class SensorCalib
{
  public:
    using PoseProvider = std::function<Pose(const FrameID&, const FrameID&)>;
    using StatusReporter = std::function<void(const std::string&)>;

    SensorCalib() = default;
    SensorCalib(FrameID reference_frame_id,
                std::map<FrameID, std::unique_ptr<Sensor>>& sensors,
                std::map<BoardID, Board>& boards);
    static std::map<BoardID, Board>
    buildBoardsFromDescriptions(const std::vector<BoardDescriptionData>& boards,
                                const std::map<FrameID, std::unique_ptr<Sensor>>& sensors,
                                const Logger& logger) noexcept;

    void setLogger(Logger logger) noexcept;
    void setConfig(const SensorCalibConfig& config) noexcept;
    const SensorCalibConfig& getConfig() const noexcept
    {
        return config_;
    }

    /// Init
    void initialize() noexcept;

    /// Inputs
    void handleMeasureRequest(bool new_board_pose, double now_sec) noexcept;
    void handleAutoMeasureTick(double now_sec) noexcept;
    void handleRemoveLastMeasurementRequest() noexcept;
    void handleSolveRequest() noexcept;
    void handleVerifyRequest() noexcept;
    void handlePreviewRequest(bool preview) noexcept;
    void handleSensorPoseResetRequest(const FrameID& from_frame_id,
                                      const FrameID& to_frame_id,
                                      PoseResetMode mode,
                                      bool reset_translation_x,
                                      bool reset_translation_y,
                                      bool reset_translation_z,
                                      bool reset_rotation) noexcept;
    void handleBoardPoseResetRequest(const FrameID& from_frame_id, const FrameID& to_frame_id) noexcept;
    void handleMeasurementUsageRequest(const FrameID& sensor_frame_id,
                                       const std::string& measurement_name,
                                       bool use) noexcept;
    void handleOptimizeSensorPoseRequest(const FrameID& from_frame_id,
                                         const FrameID& to_frame_id,
                                         bool optimize_translation_x,
                                         bool optimize_translation_y,
                                         bool optimize_translation_z,
                                         bool optimize_rotation) noexcept;
    void handleOptimizeIntrinsicsRequest(const FrameID& frame_id,
                                         const std::string& camera_model,
                                         bool optimize_k,
                                         bool optimize_d) noexcept;
    void handleResetIntrinsicsRequest(const FrameID& frame_id, IntrinsicsResetMode mode) noexcept;
    void handleComputeUncertaintiesRequest() noexcept;
    bool writeCameraInfoYaml(const std::string& directory) noexcept;
    void handleVisualizedMeasurementRequest(int measurement_idx, int measurement_id) noexcept;
    /// Outputs
    bool saveToFile(const std::string& path) const noexcept;
    bool loadFromFile(const std::string& path) noexcept;
    SensorCalibPublishData publishResults() noexcept;
    void republishResults() noexcept;
    void publishStatus(const std::string& status) noexcept;

    template<typename Archive>
    void save(Archive& ar, const unsigned int /*version*/) const
    {
        ar & reference_frame_id_;
        ar & boards_;
        ar & sensors_;
        ar & num_board_poses_;
        ar & handheld_snapshot_counts_;
    }

    template<typename Archive>
    void load(Archive& ar, const unsigned int version)
    {
        ar & reference_frame_id_;
        ar & boards_;
        ar & sensors_;
        ar & num_board_poses_;
        if (version >= 2)
        {
            ar & handheld_snapshot_counts_;
        }
        bindSensorLoggers();
    }

    BOOST_SERIALIZATION_SPLIT_MEMBER()

    FrameID reference_frame_id_;
    std::map<BoardID, Board> boards_;
    std::map<BoardID, Board> config_boards_;
    int num_board_poses_{0};
    std::map<FrameID, std::unique_ptr<Sensor>> sensors_;
    SensorCalibConfig config_;
    bool initialized_{false};
    bool preview_{false};
    bool preview_changed_{false};
    bool sensor_poses_changed_{true};
    bool board_poses_changed_{true};
    bool measurements_changed_{true};
    bool residuals_changed_{false};
    bool debug_view_changed_{true};
    bool intrinsics_changed_{true};
    std::map<FrameID, std::size_t> handheld_snapshot_counts_;
    bool suppress_status_{false};
    CalibrationResidualData residual_data_;
    std::string status_msg_{"Idle"};
    Logger logger_;
    PoseProvider pose_provider_;
    StatusReporter status_reporter_;

  private:
    /// Init
    void initSensorPoses() noexcept;
    void initBoardPoses() noexcept;

    /// Inputs
    void measure(bool new_board_pose, double now_sec, bool handheld_only = false) noexcept;
    void splitHandheldMeasurements(MeasurementIndex shared_idx, std::size_t& num_splits) noexcept;
    void discardSharedMeasurementAfterSplit(MeasurementIndex shared_idx, std::size_t num_splits) noexcept;
    void deleteLastMeasurement() noexcept;
    bool importSaved(SensorCalib other) noexcept;
    bool mergeSaved(SensorCalib other) noexcept;

    /// Calibration
    std::map<FrameID, MeasurementResidualBlocks> buildProblem(ceres::Problem& optimization_problem,
                                                              bool solve) noexcept;
    void calibrate(bool solve) noexcept;
    void verify() noexcept;
    void computeUncertainties(ceres::Problem& optimization_problem) noexcept;
    std::vector<std::set<FrameID>> unanchoredPoseComponents(ceres::Problem& optimization_problem) const noexcept;
    void clearUncertainties() noexcept;
    void invalidateUncertainties() noexcept;
    void mergeConfigBoards() noexcept;

    /// Outputs
    std::vector<EstimatedPoseData> sensorPoses(bool initial) const noexcept;

    /// Helpers
    std::string timeIndexStr(MeasurementIndex idx, std::size_t id = static_cast<std::size_t>(-1)) const noexcept;
    Pose convertToReferenceFrame(const Pose& pose, const FrameID& sensor_frame_id) const noexcept;
    void bindSensorLoggers() noexcept;
    void log(LogLevel level, std::string category, std::string text) const noexcept;
};

class CeresIterationCallback : public ceres::IterationCallback
{
  public:
    CeresIterationCallback(SensorCalib& sensor_calib) : sensor_calib_(sensor_calib)
    {
    }

    ceres::CallbackReturnType operator()(const ceres::IterationSummary& summary) override;

  private:
    SensorCalib& sensor_calib_;
};

BOOST_CLASS_VERSION(SensorCalib, 2)
