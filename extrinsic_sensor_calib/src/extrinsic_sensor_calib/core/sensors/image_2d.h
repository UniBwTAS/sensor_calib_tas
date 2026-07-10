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

#include <array>
#include <optional>

#include <boost/serialization/base_object.hpp>
#include <boost/serialization/export.hpp>

#include "sensor.h"

struct SensorType;
using ImageCoordinate = Eigen::Vector2d;
using TagMeasurement = std::array<ImageCoordinate, 4>;
using Image2DPointID = std::string;
using Image2DBoardMeasurement = std::map<Image2DPointID, TagMeasurement>;

struct Image2DMeasurement
{
    std::map<BoardID, Image2DBoardMeasurement> detections;
    cv::Mat image;

    template<typename Archive>
    void serialize(Archive& ar, const unsigned int /*version*/)
    {
        ar & detections;
        ar & image;
    }
};

struct Image2DDetections
{
    double stamp_sec{0.0};
    Image2DBoardMeasurement detections;
    cv::Mat image;
};

class Image2D : public TypedSensor<Image2DMeasurement, Image2DDetections>
{
  public:
    Image2D() = default;
    Image2D(FrameID frame_id,
            std::string camera_topic,
            double sigma_pixel,
            bool rectified,
            std::string board_config_field_name,
            std::string reference_point_name,
            VisualizationMarkerType visualization_type);
    Image2D(const SensorConfigData& config, const Logger& logger, const SensorType& sensor_type);

    void setCameraIntrinsics(CameraIntrinsics intrinsics) noexcept;

    /// Measurement
    bool takeCurrentMeasurement(const std::map<BoardID, Board>& boards,
                                MeasurementIndex measurement_idx,
                                double now_sec,
                                double max_measurement_age) noexcept override;

    /// Calibration
    MeasurementResidualBlocks addResidualBlocks(ceres::Problem& optimization_problem,
                                                std::map<BoardID, Board>& boards,
                                                bool solve) noexcept override;
    SensorResidualData evaluateResiduals(ceres::Problem& optimization_problem,
                                         const MeasurementResidualBlocks& measurement_residual_blocks,
                                         const std::map<BoardID, Board>& boards) const noexcept override;

    /// Queries
    Pose getZeroPose() noexcept override;
    const std::string& cameraTopic() const noexcept;
    std::optional<Pose> getBoardPoseFromLastMeasurement(const BoardID& board_id,
                                                        const BoardConfig& board_config) const noexcept override;
    std::map<BoardID, std::size_t> lastMeasurementDetectionCounts() const noexcept override;

    /// Visualization
    std::vector<VisualizationMarker> expectedVisualizationMarkers(const std::map<BoardID, Board>& boards,
                                                                  int measurement_idx_to_debug) const noexcept override;
    std::optional<DebugImageData> debugImage(const std::map<BoardID, Board>& boards,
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
                                             const VisualizationColor& error_color) const noexcept override;

    /// Helpers
    Eigen::Quaterniond coordinateSystemRotationToVehicleCoordinates() const noexcept override;

    /// Serialization
    template<typename Archive>
    void serialize(Archive& ar, const unsigned int /*version*/)
    {
        ar& boost::serialization::base_object<TypedSensor<Image2DMeasurement, Image2DDetections>>(*this);
        ar & sigma_pixel_;
        ar & camera_topic_;
        ar & intrinsics_;
    }

  private:
    /// Helpers
    bool hasIntrinsics() const noexcept;

    double sigma_pixel_{0.0};
    std::string camera_topic_;
    CameraIntrinsics intrinsics_;
};

template<>
std::vector<VisualizationMarker> TypedSensor<Image2DMeasurement, Image2DDetections>::measurementVisualizationMarkers(
    const std::map<BoardID, Board>&, int, int, std::size_t) const noexcept;

BOOST_CLASS_EXPORT_KEY(Image2D)
BOOST_CLASS_VERSION(Image2D, 1)
