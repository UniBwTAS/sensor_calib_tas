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
#include <functional>
#include <map>
#include <string>
#include <vector>

#include <ceres/ceres.h>
#include <opencv2/core/mat.hpp>
#include <boost/serialization/split_member.hpp>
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
    bool handheld{false};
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
    bool set_all_intrinsics_constant{false};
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

enum class IntrinsicsResetMode
{
    Trivial,
    CameraInfo
};

struct CameraIntrinsicsParameters
{
    std::string camera_model{"plumb_bob"};
    std::array<double, 4> k{};
    std::array<double, 8> d{};
};

struct CameraIntrinsicsStateData
{
    FrameID frame_id;
    bool optimizable{false};
    bool optimize_k{false};
    bool optimize_d{false};
    std::size_t num_handheld_snapshots{0};
    CameraIntrinsicsParameters current;
    std::array<double, 4> sigma_k{};
    std::array<double, 8> sigma_d{};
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
    std::array<double, 6> sigma{};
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

    bool publish_intrinsics{false};
    std::vector<CameraIntrinsicsStateData> intrinsics_states;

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
    double full_width{0.0};
    double full_height{0.0};
    double roi_x_offset{0.0};
    double roi_y_offset{0.0};

    Eigen::Vector4d k{Eigen::Vector4d::Zero()};
    Eigen::Matrix<double, 8, 1> d{Eigen::Matrix<double, 8, 1>::Zero()};
    Eigen::Matrix<double, 3, 4> rect_projection_matrix{Eigen::Matrix<double, 3, 4>::Zero()};

    Eigen::Matrix3d intrinsicMatrix() const noexcept
    {
        Eigen::Matrix3d intrinsic_matrix = Eigen::Matrix3d::Identity();
        intrinsic_matrix(0, 0) = k(0);
        intrinsic_matrix(1, 1) = k(1);
        intrinsic_matrix(0, 2) = k(2);
        intrinsic_matrix(1, 2) = k(3);
        return intrinsic_matrix;
    }

    Eigen::Matrix<double, 3, 4> projectionMatrix() const noexcept
    {
        if (rectified)
        {
            return rect_projection_matrix;
        }
        Eigen::Matrix<double, 3, 4> projection = Eigen::Matrix<double, 3, 4>::Zero();
        projection.leftCols<3>() = intrinsicMatrix();
        return projection;
    }

    bool cropped() const noexcept
    {
        return roi_x_offset != 0.0 || roi_y_offset != 0.0 || full_width != img_width || full_height != img_height;
    }

    Eigen::Matrix3d fullIntrinsicMatrix() const noexcept
    {
        Eigen::Matrix3d intrinsic_matrix = intrinsicMatrix();
        intrinsic_matrix(0, 2) += roi_x_offset;
        intrinsic_matrix(1, 2) += roi_y_offset;
        return intrinsic_matrix;
    }

    Eigen::Matrix<double, 3, 4> fullProjectionMatrix() const noexcept
    {
        Eigen::Matrix<double, 3, 4> projection = projectionMatrix();
        projection(0, 2) += roi_x_offset;
        projection(1, 2) += roi_y_offset;
        return projection;
    }

    template<typename Archive>
    void save(Archive& ar, const unsigned int /*version*/) const
    {
        ar & rectified;
        ar & img_width;
        ar & img_height;
        ar & full_width;
        ar & full_height;
        ar & roi_x_offset;
        ar & roi_y_offset;
        ar & k;
        ar & d;
        ar & rect_projection_matrix;
    }

    template<typename Archive>
    void load(Archive& ar, const unsigned int version)
    {
        if (version >= 2)
        {
            ar & rectified;
            ar & img_width;
            ar & img_height;
            ar & full_width;
            ar & full_height;
            ar & roi_x_offset;
            ar & roi_y_offset;
            ar & k;
            ar & d;
            ar & rect_projection_matrix;
            return;
        }

        Eigen::Matrix3d intrinsic_matrix;
        Eigen::Matrix<double, 5, 1> distortion_parameters;
        Eigen::Matrix<double, 3, 1> rational_denominator{Eigen::Matrix<double, 3, 1>::Zero()};
        Eigen::Matrix<double, 3, 3> rectification_matrix;
        ar & rectified;
        ar & img_width;
        ar & img_height;
        ar & intrinsic_matrix;
        ar & rect_projection_matrix;
        ar & distortion_parameters;
        ar & rectification_matrix;
        if (version >= 1)
        {
            ar & rational_denominator;
        }
        k << intrinsic_matrix(0, 0), intrinsic_matrix(1, 1), intrinsic_matrix(0, 2), intrinsic_matrix(1, 2);
        d.head<5>() = distortion_parameters;
        d.tail<3>() = rational_denominator;
        full_width = img_width;
        full_height = img_height;
    }

    BOOST_SERIALIZATION_SPLIT_MEMBER()
};

BOOST_CLASS_VERSION(CameraIntrinsics, 2)
