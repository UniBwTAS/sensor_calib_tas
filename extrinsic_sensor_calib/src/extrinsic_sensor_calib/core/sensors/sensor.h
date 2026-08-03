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

#include <algorithm>
#include <array>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <ceres/ceres.h>
#include <Eigen/Geometry>
#include <boost/serialization/base_object.hpp>
#include <boost/serialization/version.hpp>

#include "../board.h"
#include "../types.h"

class NormalEquationsCovariance;

class Sensor
{
  public:
    struct OptimizePoseConfig
    {
        bool optimize_translation_x{true};
        bool optimize_translation_y{true};
        bool optimize_translation_z{true};
        bool optimize_rotation{true};

        template<typename Archive>
        void serialize(Archive& ar, const unsigned int /*version*/)
        {
            ar & optimize_translation_x;
            ar & optimize_translation_y;
            ar & optimize_translation_z;
            ar & optimize_rotation;
        }
    };

    Sensor() = default;
    Sensor(FrameID frame_id,
           std::string board_config_field_name,
           std::string reference_point_name,
           VisualizationMarkerType visualization_type);

    void setLogger(Logger logger) noexcept;

    /// Measurement
    virtual bool takeCurrentMeasurement(const std::map<BoardID, Board>& boards,
                                        MeasurementIndex measurement_idx,
                                        double now_sec,
                                        double max_measurement_age) noexcept = 0;
    virtual bool hasMeasurements() const noexcept = 0;
    virtual void mergeMeasurementsFrom(const Sensor& other, MeasurementIndex measurement_idx_offset) noexcept = 0;
    virtual void appendEmptyMeasurements(MeasurementIndex measurement_idx_offset,
                                         int num_measurement_indices) noexcept = 0;
    virtual std::size_t numMeasurements(MeasurementIndex measurement_idx) const noexcept = 0;
    virtual std::size_t popLastMeasurement(MeasurementIndex measurement_idx) noexcept = 0;
    virtual void eraseMeasurementIndex(MeasurementIndex measurement_idx) noexcept = 0;
    virtual std::vector<MeasurementIndexData> measurementIndices() const noexcept = 0;
    virtual std::vector<std::string> measurementNames() const noexcept = 0;
    virtual bool splitLastMeasurement(MeasurementIndex from_idx, const BoardID& board_id, MeasurementIndex to_idx) noexcept = 0;

    /// Calibration
    virtual void addParameterBlocks(ceres::Problem& optimization_problem,
                                    bool set_sensor_pose_constant,
                                    bool set_intrinsics_constant) noexcept;
    virtual void extractUncertainties(NormalEquationsCovariance& covariance,
                                      ceres::Problem& optimization_problem) noexcept;
    virtual void clearUncertainties() noexcept;
    virtual MeasurementResidualBlocks
    addResidualBlocks(ceres::Problem& optimization_problem, std::map<BoardID, Board>& boards, bool solve) noexcept = 0;
    virtual SensorResidualData evaluateResiduals(ceres::Problem& optimization_problem,
                                                 const MeasurementResidualBlocks& measurement_residual_blocks,
                                                 const std::map<BoardID, Board>& boards) const noexcept = 0;
    std::optional<EstimatedPoseData> estimatedPose(const Sensor& reference_sensor) const noexcept;

    /// Queries
    virtual Pose getZeroPose() noexcept;
    virtual std::optional<Pose> getBoardPoseFromLastMeasurement(const BoardID& board_id,
                                                                const BoardConfig& board_config) const noexcept = 0;
    virtual std::map<BoardID, std::size_t> lastMeasurementDetectionCounts() const noexcept = 0;
    virtual std::pair<double, std::size_t> currentDetectionStatus() const noexcept = 0;

    /// Visualization
    virtual std::vector<VisualizationMarker>
    measurementVisualizationMarkers(const std::map<BoardID, Board>& boards,
                                    int measurement_idx_to_debug,
                                    int measurement_id_to_debug,
                                    std::size_t num_board_poses) const noexcept;
    virtual std::vector<VisualizationMarker> expectedVisualizationMarkers(const std::map<BoardID, Board>& boards,
                                                                          int measurement_idx_to_debug) const noexcept;
    virtual std::optional<DebugImageData> debugImage(const std::map<BoardID, Board>& boards,
                                                     int measurement_idx_to_debug,
                                                     int measurement_id_to_debug,
                                                     std::size_t num_board_poses,
                                                     bool show_camera_image_in_debug_image,
                                                     bool show_error_lines,
                                                     bool show_pred_corner_points,
                                                     bool show_measured_corner_points,
                                                     bool show_all_measurements,
                                                     const VisualizationColor& measurement_color,
                                                     const VisualizationColor& prediction_color,
                                                     const VisualizationColor& accumulated_color,
                                                     const VisualizationColor& error_color) const noexcept;

    /// Helpers
    virtual std::string augmentBoardConfig(BoardConfig& board_config,
                                           const BoardDescriptionData& board_description) const noexcept;
    virtual Eigen::Quaterniond coordinateSystemRotationToVehicleCoordinates() const noexcept;

    /// Serialization
    template<typename Archive>
    void serialize(Archive& ar, const unsigned int /*version*/)
    {
        ar & frame_id_;
        ar & pose_;
        ar & initial_pose_;
        ar & optimize_pose_;
        ar & measurement_usage_;
        ar & board_config_field_name_;
        ar & reference_point_name_;
        ar & visualization_type_;
    }

    FrameID frame_id_;
    std::string board_config_field_name_;
    Pose pose_;
    Pose initial_pose_;
    OptimizePoseConfig optimize_pose_;
    std::map<std::string, bool> measurement_usage_;
    std::array<double, 6> pose_sigma_{};

  protected:
    /// Helpers
    bool useMeasurement(const BoardID& board_id,
                        MeasurementIndex measurement_idx,
                        MeasurementID measurement_id) const noexcept;
    static std::string
    measurementName(const BoardID& board_id, MeasurementIndex measurement_idx, MeasurementID measurement_id) noexcept;

    /// Logging
    void log(LogLevel level, std::string category, std::string text) const noexcept;

    std::string reference_point_name_;
    VisualizationMarkerType visualization_type_{VisualizationMarkerType::Sphere};

  private:
    Logger logger_;
};

inline Eigen::Vector3d toVisualizationPosition(const Eigen::Vector3d& cartesian) noexcept
{
    return cartesian;
}

template<typename Measurement, typename Detection>
class TypedSensor : public Sensor
{
  public:
    TypedSensor() = default;
    TypedSensor(FrameID frame_id,
                std::string board_config_field_name,
                std::string reference_point_name,
                VisualizationMarkerType visualization_type)
        : Sensor(frame_id, board_config_field_name, reference_point_name, visualization_type)
    {
    }

    void setDetections(Detection detection) noexcept;

    /// Measurement
    bool takeCurrentMeasurement(const std::map<BoardID, Board>& boards,
                                MeasurementIndex measurement_idx,
                                double now_sec,
                                double max_measurement_age) noexcept override;
    bool hasMeasurements() const noexcept override;
    void mergeMeasurementsFrom(const Sensor& other, MeasurementIndex measurement_idx_offset) noexcept override;
    void appendEmptyMeasurements(MeasurementIndex measurement_idx_offset,
                                 int num_measurement_indices) noexcept override;
    std::size_t numMeasurements(MeasurementIndex measurement_idx) const noexcept override;
    std::size_t popLastMeasurement(MeasurementIndex measurement_idx) noexcept override;
    void eraseMeasurementIndex(MeasurementIndex measurement_idx) noexcept override;
    std::vector<MeasurementIndexData> measurementIndices() const noexcept override;
    std::vector<std::string> measurementNames() const noexcept override;
    bool splitLastMeasurement(MeasurementIndex from_idx,
                              const BoardID& board_id,
                              MeasurementIndex to_idx) noexcept override;

    /// Queries
    std::pair<double, std::size_t> currentDetectionStatus() const noexcept override;
    std::map<BoardID, std::size_t> lastMeasurementDetectionCounts() const noexcept override;

    /// Visualization
    std::vector<VisualizationMarker>
    measurementVisualizationMarkers(const std::map<BoardID, Board>& boards,
                                    int measurement_idx_to_debug,
                                    int measurement_id_to_debug,
                                    std::size_t num_board_poses) const noexcept override;

    /// Serialization
    template<typename Archive>
    void serialize(Archive& ar, const unsigned int /*version*/)
    {
        ar& boost::serialization::base_object<Sensor>(*this);
        ar & measurements_;
    }

  protected:
    std::map<MeasurementIndex, std::vector<Measurement>> measurements_;
    std::optional<Detection> current_detections_;
};

template<typename Measurement, typename Detection>
void TypedSensor<Measurement, Detection>::setDetections(Detection detection) noexcept
{
    current_detections_ = std::move(detection);
}

template<typename Measurement, typename Detection>
bool TypedSensor<Measurement, Detection>::takeCurrentMeasurement(const std::map<BoardID, Board>& boards,
                                                                 const MeasurementIndex measurement_idx,
                                                                 const double now_sec,
                                                                 const double max_measurement_age) noexcept
{
    log(LogLevel::Debug, "Measurement", "Collecting measurements for sensor '" + frame_id_ + "'...");
    Measurement new_measurement;

    if (!current_detections_ || current_detections_->stamp_sec <= 0.0 ||
        (now_sec - current_detections_->stamp_sec) >= max_measurement_age)
    {
        log(LogLevel::Warn, "Measurement", "No measurements for sensor '" + frame_id_ + "'");
        measurements_[measurement_idx].push_back(new_measurement);
        return false;
    }

    std::size_t num_measurements{0};
    for (const auto& board_elem : boards)
    {
        const BoardID& board_id = board_elem.first;
        for (const auto& measured_point_elem : current_detections_->detections)
        {
            const BoardConfig& config = board_elem.second.config_;
            if (!config.count(board_config_field_name_) ||
                !config.at(board_config_field_name_).count(measured_point_elem.first))
                continue;
            new_measurement.detections[board_id][measured_point_elem.first] = measured_point_elem.second;
            ++num_measurements;
        }
    }

    measurements_[measurement_idx].push_back(new_measurement);
    log(LogLevel::Info,
        "Measurement",
        "Found " + std::to_string(num_measurements) + " measurements for sensor '" + frame_id_ + "'");
    return num_measurements > 0;
}

template<typename Measurement, typename Detection>
bool TypedSensor<Measurement, Detection>::hasMeasurements() const noexcept
{
    return !measurements_.empty();
}


template<typename Measurement, typename Detection>
void TypedSensor<Measurement, Detection>::mergeMeasurementsFrom(const Sensor& other,
                                                                const MeasurementIndex measurement_idx_offset) noexcept
{
    const TypedSensor<Measurement, Detection>* other_sensor =
        dynamic_cast<const TypedSensor<Measurement, Detection>*>(&other);
    if (!other_sensor || other_sensor->board_config_field_name_ != board_config_field_name_)
    {
        return;
    }

    for (const auto& measurements_for_measidx_elem : other_sensor->measurements_)
    {
        measurements_[measurements_for_measidx_elem.first + measurement_idx_offset] =
            measurements_for_measidx_elem.second;
    }
}

template<typename Measurement, typename Detection>
void TypedSensor<Measurement, Detection>::appendEmptyMeasurements(const MeasurementIndex measurement_idx_offset,
                                                                  const int num_measurement_indices) noexcept
{
    for (int idx = 0; idx < num_measurement_indices; ++idx)
    {
        measurements_[idx + measurement_idx_offset].push_back(Measurement{});
    }
    if (num_measurement_indices > 0)
    {
        log(LogLevel::Warn,
            "IO",
            "Added " + std::to_string(num_measurement_indices) + " empty measurements for '" + frame_id_ + "'.");
    }
}

template<typename Measurement, typename Detection>
std::size_t TypedSensor<Measurement, Detection>::numMeasurements(const MeasurementIndex measurement_idx) const noexcept
{
    if (!measurements_.count(measurement_idx))
    {
        return 0;
    }

    return measurements_.at(measurement_idx).size();
}

template<typename Measurement, typename Detection>
std::size_t TypedSensor<Measurement, Detection>::popLastMeasurement(const MeasurementIndex measurement_idx) noexcept
{
    if (!measurements_.count(measurement_idx) || measurements_.at(measurement_idx).empty())
    {
        return 0;
    }

    measurements_.at(measurement_idx).pop_back();
    return measurements_.at(measurement_idx).size();
}

template<typename Measurement, typename Detection>
void TypedSensor<Measurement, Detection>::eraseMeasurementIndex(const MeasurementIndex measurement_idx) noexcept
{
    measurements_.erase(measurement_idx);
}

template<typename Measurement, typename Detection>
std::vector<MeasurementIndexData> TypedSensor<Measurement, Detection>::measurementIndices() const noexcept
{
    std::vector<MeasurementIndexData> measurement_indices;
    for (const auto& [idx, measurements_for_idx] : measurements_)
    {
        for (std::size_t id = 0; id < measurements_for_idx.size(); ++id)
        {
            measurement_indices.push_back(MeasurementIndexData{idx, id});
        }
    }

    return measurement_indices;
}

template<typename Measurement, typename Detection>
std::vector<std::string> TypedSensor<Measurement, Detection>::measurementNames() const noexcept
{
    std::vector<std::string> names;
    for (const auto& [measurement_idx, measurements_for_idx] : measurements_)
    {
        for (std::size_t id = 0; id < measurements_for_idx.size(); ++id)
        {
            for (const auto& board_elem : measurements_for_idx[id].detections)
            {
                names.push_back(measurementName(board_elem.first, measurement_idx, id));
            }
        }
    }
    return names;
}

template<typename Measurement, typename Detection>
bool TypedSensor<Measurement, Detection>::splitLastMeasurement(const MeasurementIndex from_idx,
                                                               const BoardID& board_id,
                                                               const MeasurementIndex to_idx) noexcept
{
    if (!measurements_.count(from_idx) || measurements_.at(from_idx).empty())
    {
        return false;
    }

    Measurement& source = measurements_.at(from_idx).back();
    const auto board_elem = source.detections.find(board_id);
    if (board_elem == source.detections.end() || board_elem->second.empty())
    {
        return false;
    }

    Measurement split;
    split.detections[board_id] = std::move(board_elem->second);
    source.detections.erase(board_elem);
    measurements_[to_idx].push_back(std::move(split));
    return true;
}

template<typename Measurement, typename Detection>
std::pair<double, std::size_t> TypedSensor<Measurement, Detection>::currentDetectionStatus() const noexcept
{
    if (!current_detections_)
    {
        return {0.0, 0};
    }
    return {current_detections_->stamp_sec, current_detections_->detections.size()};
}

template<typename Measurement, typename Detection>
std::map<BoardID, std::size_t> TypedSensor<Measurement, Detection>::lastMeasurementDetectionCounts() const noexcept
{
    std::map<BoardID, std::size_t> detection_counts;
    if (measurements_.empty())
    {
        return detection_counts;
    }

    const Measurement& last_measurement = measurements_.rbegin()->second.back();
    for (const auto& board_measurement_elem : last_measurement.detections)
    {
        const std::size_t num_detections = board_measurement_elem.second.size();
        if (num_detections >= 3)
        {
            detection_counts[board_measurement_elem.first] = num_detections;
        }
    }

    return detection_counts;
}

template<typename Measurement, typename Detection>
std::vector<VisualizationMarker>
TypedSensor<Measurement, Detection>::measurementVisualizationMarkers(const std::map<BoardID, Board>& boards,
                                                                     const int measurement_idx_to_debug,
                                                                     const int measurement_id_to_debug,
                                                                     const std::size_t num_board_poses) const noexcept
{
    std::vector<VisualizationMarker> markers;
    if (measurements_.empty())
        return markers;

    int measurement_idx = std::min(measurement_idx_to_debug, int(num_board_poses) - 1);
    if (measurement_idx == -1)
        measurement_idx = int(num_board_poses) - 1;

    const std::vector<Measurement>& measurements_for_measidx = measurements_.at(measurement_idx);
    int measurement_id = std::min(measurement_id_to_debug, int(measurements_for_measidx.size()) - 1);
    if (measurement_id == -1)
        measurement_id = int(measurements_for_measidx.size()) - 1;

    const Measurement& selected_measurement = measurements_for_measidx.at(measurement_id);
    const double default_point_size{0.1};
    const std::string measured_marker_ns_prefix{"measured_" + reference_point_name_ + "_"};
    for (const auto& board_elem : selected_measurement.detections)
    {
        for (const auto& measured_point_elem : board_elem.second)
        {
            double point_size{default_point_size};

            if (boards.count(board_elem.first))
            {
                const BoardConfig& config = boards.at(board_elem.first).config_;
                if (config.count(board_config_field_name_))
                {
                    const auto& points = config.at(board_config_field_name_);
                    if (points.count(measured_point_elem.first))
                        point_size = points.at(measured_point_elem.first).size;
                }
            }

            markers.push_back(VisualizationMarker(frame_id_,
                                                  measured_marker_ns_prefix + frame_id_,
                                                  static_cast<int>(markers.size()),
                                                  visualization_type_,
                                                  toVisualizationPosition(measured_point_elem.second),
                                                  Eigen::Vector3d::Constant(point_size)));
        }
    }
    return markers;
}

BOOST_CLASS_VERSION(Sensor, 1)
