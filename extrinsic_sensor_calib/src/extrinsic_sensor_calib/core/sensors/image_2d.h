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
    void initializeIntrinsics(const CameraIntrinsics& intrinsics) noexcept;
    bool hasIntrinsics() const noexcept;
    CameraIntrinsics intrinsics_;
    std::string camera_model_{"plumb_bob"};
    std::string yaml_file_;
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

    /// Intrinsics
    bool intrinsicsOptimizable() const noexcept;
    void addImportedMeasurement(MeasurementIndex measurement_idx, Image2DMeasurement measurement) noexcept;
    bool applyIntrinsicsOptimizeRequest(const std::string& camera_model, bool optimize_k, bool optimize_d) noexcept;
    bool calibratedPreview(const cv::Mat& raw_image, cv::Mat& rectified) noexcept;
    bool resetIntrinsics(IntrinsicsResetMode mode) noexcept;
    CameraIntrinsicsStateData intrinsicsState() const noexcept;

    /// Measurement
    bool takeCurrentMeasurement(const std::map<BoardID, Board>& boards,
                                MeasurementIndex measurement_idx,
                                double now_sec,
                                double max_measurement_age) noexcept override;

    /// Calibration
    void addParameterBlocks(ceres::Problem& optimization_problem,
                            bool set_sensor_pose_constant,
                            bool set_intrinsics_constant) noexcept override;
    void extractUncertainties(NormalEquationsCovariance& covariance,
                              ceres::Problem& optimization_problem) noexcept override;
    void clearUncertainties() noexcept override;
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
    void serialize(Archive& ar, const unsigned int version)
    {
        ar& boost::serialization::base_object<TypedSensor<Image2DMeasurement, Image2DDetections>>(*this);
        ar & sigma_pixel_;
        ar & camera_topic_;
        ar & intrinsics_;
        if (version >= 2)
        {
            ar & camera_model_;
            ar & optimize_intrinsics_k_;
            ar & optimize_intrinsics_d_;
            ar & camera_info_intrinsics_;
            ar & has_camera_info_;
            ar & intrinsics_initialized_;
            ar & focal_length_mm_;
            ar & pixel_size_um_;
            ar & fov_deg_;
            ar & yaml_file_;
        }
        else if (Archive::is_loading::value)
        {
            intrinsics_initialized_ = intrinsics_.img_width > 0;
            camera_model_ = intrinsics_.d.tail<3>().isZero(0.0) ? "plumb_bob" : "rational_polynomial";
        }
    }

  private:
    /// Helpers
    bool intrinsicsOptimizationActive() const noexcept;
    bool trivialIntrinsics(CameraIntrinsics& result) const noexcept;

    double sigma_pixel_{0.0};
    std::string camera_topic_;

    bool optimize_intrinsics_k_{false};
    bool optimize_intrinsics_d_{false};
    CameraIntrinsics camera_info_intrinsics_;
    bool has_camera_info_{false};
    bool intrinsics_initialized_{false};
    double focal_length_mm_{0.0};
    double pixel_size_um_{0.0};
    double fov_deg_{0.0};
    std::array<double, 4> sigma_k_{};
    std::array<double, 8> sigma_d_{};
    cv::Mat rectify_map1_;
    cv::Mat rectify_map2_;
    Eigen::Vector4d rectify_cached_k_{Eigen::Vector4d::Zero()};
    Eigen::Matrix<double, 8, 1> rectify_cached_d_{Eigen::Matrix<double, 8, 1>::Zero()};
    int rectify_cached_width_{0};
    int rectify_cached_height_{0};
};

template<>
std::vector<VisualizationMarker> TypedSensor<Image2DMeasurement, Image2DDetections>::measurementVisualizationMarkers(
    const std::map<BoardID, Board>&, int, int, std::size_t) const noexcept;

BOOST_CLASS_EXPORT_KEY(Image2D)
BOOST_CLASS_VERSION(Image2D, 2)
