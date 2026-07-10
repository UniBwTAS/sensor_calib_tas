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
#include <string>
#include <vector>

#include <ceres/ceres.h>
#include <opencv2/core/mat.hpp>
#include <boost/serialization/version.hpp>
#include <Eigen/Geometry>

using BoardID = std::string;
using FrameID = std::string;
using MeasurementIndex = std::size_t;
using MeasurementID = std::size_t;
using BoardPointID = std::string;

struct Pose
{
    Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};

    Eigen::Isometry3d transform() const noexcept
    {
        return (Eigen::Translation3d(translation) * Eigen::Isometry3d(rotation)).inverse();
    }

    template<typename Archive>
    void serialize(Archive& ar, const unsigned int /*version*/)
    {
        ar & translation;
        ar & rotation.coeffs();
    }
};

enum class LogLevel
{
    Debug,
    Info,
    Warn,
    Error,
    Fatal
};

struct LogMessage
{
    LogLevel level{LogLevel::Info};
    std::string category;
    std::string text;
};

using Logger = std::function<void(const LogMessage&)>;

struct BoardElementConfigData
{
    BoardPointID id;
    std::map<std::string, double> numeric_params;
};

struct BoardDescriptionData
{
    std::string name;
    std::map<std::string, std::vector<BoardElementConfigData>> members;
};

struct SensorConfigData
{
    FrameID frame_id;
    std::map<std::string, std::string> string_params;
    std::map<std::string, double> numeric_params;
    std::map<std::string, bool> bool_params;
};

struct SensorCalibConfig
{
    double max_measurement_age{2.0};
    bool use_optimized_sensor_pose_for_board_init{false};
    bool set_all_board_poses_constant{false};
    bool set_all_sensor_poses_constant{false};
    double max_solver_time{30.0};

    int measurement_idx_to_debug{-1};
    int measurement_id_to_debug{-1};

    bool show_camera_image_in_debug_image{true};
    bool show_error_lines{true};
    bool show_pred_corner_points{true};
    bool show_measured_corner_points{true};
    bool show_all_measurements{false};
};

enum class PoseResetMode
{
    Zero,
    Current,
    Initial
};

struct MeasurementIndexData
{
    MeasurementIndex measurement_idx{0};
    MeasurementID measurement_id{0};
};

using BoardResidualBlockIDs = std::map<BoardID, std::vector<ceres::ResidualBlockId>>;
using MeasurementResidualBlocks = std::map<MeasurementIndex, std::vector<BoardResidualBlockIDs>>;

struct ResidualData
{
    std::string name;
    std::string unit;
    double scale{1.0};
    Eigen::VectorXd residuals{Eigen::VectorXd(0)};
};

struct SensorResidualData
{
    std::vector<ResidualData> current;
    std::vector<ResidualData> overall;
};

struct FramedResidualData
{
    FrameID frame_id;
    ResidualData residual;
};

struct CalibrationResidualData
{
    std::vector<FramedResidualData> current;
    std::vector<FramedResidualData> overall;
};

struct EstimatedPoseData
{
    FrameID child_frame_id;
    Pose pose;
    Pose pose_in_vehicle_coordinate_system;
};

struct VisualizationColor
{
    double red{0.0};
    double green{0.0};
    double blue{0.0};
    double alpha{1.0};
};

enum class VisualizationMarkerType
{
    Sphere,
    Cube
};

struct VisualizationMarker
{
    FrameID frame_id;
    std::string ns;
    int id{0};
    VisualizationMarkerType type{VisualizationMarkerType::Sphere};
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d scale{Eigen::Vector3d::Ones()};
    std::vector<Eigen::Vector3d> points;
    VisualizationColor color;

    VisualizationMarker(const FrameID& frame_id,
                        const std::string& ns,
                        const int id,
                        const VisualizationMarkerType type,
                        const Eigen::Vector3d& position,
                        const Eigen::Vector3d& scale,
                        const std::vector<Eigen::Vector3d>& points = {}) noexcept
        : frame_id(frame_id), ns(ns), id(id), type(type), position(position), scale(scale), points(points)
    {
    }
};

struct DebugImageData
{
    FrameID frame_id;
    cv::Mat image;
};

struct SensorCalibPublishData
{
    FrameID reference_frame_id;
    std::string status_msg;

    bool publish_residuals{false};
    CalibrationResidualData residual_data;

    bool publish_sensor_poses{false};
    std::vector<EstimatedPoseData> sensor_estimated_poses;
    std::vector<EstimatedPoseData> tf_sensor_poses;

    bool publish_board_poses{false};
    std::vector<EstimatedPoseData> board_estimated_poses;

    bool publish_measurement_indices{false};
    std::vector<MeasurementIndexData> measurement_indices;

    std::vector<VisualizationMarker> measurement_markers;
    std::vector<VisualizationMarker> expected_markers;
    bool publish_debug_images{false};
    std::vector<DebugImageData> debug_images;
};

struct CameraIntrinsics
{
    bool rectified{false};
    double img_width{0.0};
    double img_height{0.0};

    Eigen::Matrix3d intrinsic_matrix;
    Eigen::Matrix<double, 3, 4> projection_matrix;
    Eigen::Matrix<double, 5, 1> distortion_parameters;
    Eigen::Matrix<double, 3, 3> rectification_matrix;
    // k4,k5,k6 of OpenCV's rational model; zero = plumb_bob
    Eigen::Matrix<double, 3, 1> rational_denominator{Eigen::Matrix<double, 3, 1>::Zero()};

    template<typename Archive>
    void serialize(Archive& ar, const unsigned int version)
    {
        ar & rectified;
        ar & img_width;
        ar & img_height;
        ar & intrinsic_matrix;
        ar & projection_matrix;
        ar & distortion_parameters;
        ar & rectification_matrix;
        if (version >= 1)
        {
            ar & rational_denominator;
        }
    }
};

BOOST_CLASS_VERSION(CameraIntrinsics, 1)
