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
#include <array>
#include <cmath>
#include <utility>

#include <Eigen/Geometry>

#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/imgproc.hpp>

#include "../boost_serialization.hpp"
#include "../covariance.h"
#include "sensor_registry.h"

#include "image_2d.h"

class Image2DVariableIntrinsicsCostFunctor
{
  public:
    using CostFunction = ceres::AutoDiffCostFunction<Image2DVariableIntrinsicsCostFunctor, 12, 3, 4, 3, 4, 4, 8>;

    Image2DVariableIntrinsicsCostFunctor(const double tag_size,
                                         const std::array<Eigen::Vector2d, 4>& measured_image_corner_positions,
                                         const Eigen::Isometry3d& board_from_tag,
                                         const double sigma)
        : tag_size_(tag_size),
          measured_image_corner_positions_(measured_image_corner_positions),
          board_from_tag_(board_from_tag),
          sigma_(sigma)
    {
    }

    template<typename T, typename S>
    static Eigen::Matrix<T, 2, 1> predictCornerPosition(const Eigen::Matrix<T, 3, 1>& camera_point,
                                                        const S* const k_raw,
                                                        const S* const d_raw) noexcept
    {
        const Eigen::Matrix<T, 2, 1> normalized = camera_point.hnormalized();
        const T x = normalized.x();
        const T y = normalized.y();
        const T r2 = x * x + y * y;
        const T r4 = r2 * r2;
        const T r6 = r4 * r2;
        const T barrel = (static_cast<T>(1) + d_raw[0] * r2 + d_raw[1] * r4 + d_raw[4] * r6) /
                         (static_cast<T>(1) + d_raw[5] * r2 + d_raw[6] * r4 + d_raw[7] * r6);
        const T a1 = static_cast<T>(2) * x * y;
        const T xd = x * barrel + d_raw[2] * a1 + d_raw[3] * (r2 + static_cast<T>(2) * x * x);
        const T yd = y * barrel + d_raw[2] * (r2 + static_cast<T>(2) * y * y) + d_raw[3] * a1;
        return Eigen::Matrix<T, 2, 1>(k_raw[0] * xd + k_raw[2], k_raw[1] * yd + k_raw[3]);
    }

    template<typename T>
    bool operator()(const T* const ref_to_board_translation_raw,
                    const T* const ref_to_board_quaternion_raw,
                    const T* const ref_to_camera_translation_raw,
                    const T* const ref_to_camera_quaternion_raw,
                    const T* const k_raw,
                    const T* const d_raw,
                    T* residuals) const noexcept
    {
        using Vector3 = Eigen::Matrix<T, 3, 1>;
        using Quaternion = Eigen::Quaternion<T>;
        using HTM = Eigen::Transform<T, 3, Eigen::Isometry>;

        const Vector3 ref_t_ref2board = Eigen::Map<const Vector3>(ref_to_board_translation_raw);
        const Vector3 ref_t_ref2camera = Eigen::Map<const Vector3>(ref_to_camera_translation_raw);

        const Quaternion ref_R_board = Eigen::Map<const Quaternion>(ref_to_board_quaternion_raw);
        const Quaternion ref_R_camera = Eigen::Map<const Quaternion>(ref_to_camera_quaternion_raw);

        const HTM ref_from_board = Eigen::Translation<T, 3>(ref_t_ref2board) * HTM(ref_R_board);
        const HTM ref_from_camera = Eigen::Translation<T, 3>(ref_t_ref2camera) * HTM(ref_R_camera);
        const HTM camera_from_ref = ref_from_camera.inverse();

        for (int i = 0; i < 4; i++)
        {
            Eigen::Vector3d tag_corner_position;
            const double half_tag_size = tag_size_ / 2.0;

            switch (i)
            {
                case 0:
                    tag_corner_position = Eigen::Vector3d(-half_tag_size, -half_tag_size, 0.0);
                    break;
                case 1:
                    tag_corner_position = Eigen::Vector3d(+half_tag_size, -half_tag_size, 0.0);
                    break;
                case 2:
                    tag_corner_position = Eigen::Vector3d(+half_tag_size, +half_tag_size, 0.0);
                    break;
                case 3:
                default:
                    tag_corner_position = Eigen::Vector3d(-half_tag_size, +half_tag_size, 0.0);
                    break;
            }

            const Vector3 board_point_position = board_from_tag_ * tag_corner_position.cast<T>();
            const Vector3 camera_point_position = camera_from_ref * ref_from_board * board_point_position;

            const Eigen::Matrix<T, 2, 1> predicted_image_position =
                predictCornerPosition(camera_point_position, k_raw, d_raw);

            residuals[i * 3 + 0] =
                (predicted_image_position.x() - static_cast<T>(measured_image_corner_positions_[i].x())) *
                static_cast<T>(1.0 / sigma_);
            residuals[i * 3 + 1] =
                (predicted_image_position.y() - static_cast<T>(measured_image_corner_positions_[i].y())) *
                static_cast<T>(1.0 / sigma_);

            if (camera_point_position[2] <= static_cast<T>(0))
            {
                residuals[i * 3 + 2] = camera_point_position[2] * static_cast<T>(1000);
            }
            else
            {
                residuals[i * 3 + 2] = static_cast<T>(0);
            }
        }

        return true;
    }

  private:
    const double tag_size_;
    const std::array<Eigen::Vector2d, 4> measured_image_corner_positions_;
    const Eigen::Isometry3d board_from_tag_;
    const double sigma_;
};

class Image2DCostFunctor
{
  public:
    using CostFunction = ceres::AutoDiffCostFunction<Image2DCostFunctor, 12, 3, 4, 3, 4>;

    Image2DCostFunctor(const double tag_size,
                       const std::array<Eigen::Vector2d, 4>& measured_image_corner_positions,
                       const Eigen::Isometry3d& board_from_tag,
                       const CameraIntrinsics& camera_intrinsics,
                       const double sigma)
        : tag_size_(tag_size),
          measured_image_corner_positions_(measured_image_corner_positions),
          board_from_tag_(board_from_tag),
          camera_intrinsics_(camera_intrinsics),
          sigma_(sigma)
    {
    }

    template<typename T>
    static Eigen::Matrix<T, 2, 1> predictCornerPosition(const Eigen::Matrix<T, 3, 1>& camera_point,
                                                        const CameraIntrinsics& camera_intrinsics) noexcept
    {
        if (camera_intrinsics.rectified)
        {
            return (camera_intrinsics.rect_projection_matrix * camera_point.homogeneous()).hnormalized();
        }

        return Image2DVariableIntrinsicsCostFunctor::predictCornerPosition(
            camera_point, camera_intrinsics.k.data(), camera_intrinsics.d.data());
    }

    template<typename T>
    bool operator()(const T* const ref_to_board_translation_raw,
                    const T* const ref_to_board_quaternion_raw,
                    const T* const ref_to_camera_translation_raw,
                    const T* const ref_to_camera_quaternion_raw,
                    T* residuals) const noexcept
    {
        using Vector3 = Eigen::Matrix<T, 3, 1>;
        using Quaternion = Eigen::Quaternion<T>;
        using HTM = Eigen::Transform<T, 3, Eigen::Isometry>;

        const Vector3 ref_t_ref2board = Eigen::Map<const Vector3>(ref_to_board_translation_raw);
        const Vector3 ref_t_ref2camera = Eigen::Map<const Vector3>(ref_to_camera_translation_raw);

        const Quaternion ref_R_board = Eigen::Map<const Quaternion>(ref_to_board_quaternion_raw);
        const Quaternion ref_R_camera = Eigen::Map<const Quaternion>(ref_to_camera_quaternion_raw);

        const HTM ref_from_board = Eigen::Translation<T, 3>(ref_t_ref2board) * HTM(ref_R_board);
        const HTM ref_from_camera = Eigen::Translation<T, 3>(ref_t_ref2camera) * HTM(ref_R_camera);
        const HTM camera_from_ref = ref_from_camera.inverse();

        for (int i = 0; i < 4; i++)
        {
            Eigen::Vector3d tag_corner_position;
            const double half_tag_size = tag_size_ / 2.0;

            switch (i)
            {
                case 0:
                    tag_corner_position = Eigen::Vector3d(-half_tag_size, -half_tag_size, 0.0);
                    break;
                case 1:
                    tag_corner_position = Eigen::Vector3d(+half_tag_size, -half_tag_size, 0.0);
                    break;
                case 2:
                    tag_corner_position = Eigen::Vector3d(+half_tag_size, +half_tag_size, 0.0);
                    break;
                case 3:
                default:
                    tag_corner_position = Eigen::Vector3d(-half_tag_size, +half_tag_size, 0.0);
                    break;
            }

            const Vector3 board_point_position = board_from_tag_ * tag_corner_position.cast<T>();
            const Vector3 camera_point_position = camera_from_ref * ref_from_board * board_point_position;

            const Eigen::Matrix<T, 2, 1> predicted_image_position =
                predictCornerPosition(camera_point_position, camera_intrinsics_);

            residuals[i * 3 + 0] =
                (predicted_image_position.x() - static_cast<T>(measured_image_corner_positions_[i].x())) *
                static_cast<T>(1.0 / sigma_);
            residuals[i * 3 + 1] =
                (predicted_image_position.y() - static_cast<T>(measured_image_corner_positions_[i].y())) *
                static_cast<T>(1.0 / sigma_);

            if (camera_point_position[2] <= static_cast<T>(0))
            {
                residuals[i * 3 + 2] = camera_point_position[2] * static_cast<T>(1000);
            }
            else
            {
                residuals[i * 3 + 2] = static_cast<T>(0);
            }
        }

        return true;
    }

  private:
    const double tag_size_;
    const std::array<Eigen::Vector2d, 4> measured_image_corner_positions_;
    const Eigen::Isometry3d board_from_tag_;
    const CameraIntrinsics camera_intrinsics_;
    const double sigma_;
};

Image2D::Image2D(FrameID frame_id,
                 std::string camera_topic,
                 const double sigma_pixel,
                 const bool rectified,
                 std::string board_config_field_name,
                 std::string reference_point_name,
                 const VisualizationMarkerType visualization_type)
    : TypedSensor<Image2DMeasurement, Image2DDetections>(
          frame_id, board_config_field_name, reference_point_name, visualization_type),
      sigma_pixel_(sigma_pixel),
      camera_topic_(camera_topic)
{
    intrinsics_.rectified = rectified;
}

Image2D::Image2D(const SensorConfigData& config, const Logger& logger, const SensorType& sensor_type)
    : TypedSensor<Image2DMeasurement, Image2DDetections>(config.frame_id,
                                                         sensor_type.board_config_field_name,
                                                         sensor_type.reference_point_name,
                                                         sensor_type.visualization_type)
{
    const std::function<double(const std::string&, double)> sigma_param =
        [&](const std::string& name, const double default_val)
    { return config.numeric_params.count(name) ? config.numeric_params.at(name) : default_val; };
    sigma_pixel_ = sigma_param("sigma", 0.2);
    focal_length_mm_ = sigma_param("focal_length_mm", 0.0);
    pixel_size_um_ = sigma_param("pixel_size_um", 0.0);
    fov_deg_ = sigma_param("fov_deg", 0.0);

    camera_topic_ =
        config.string_params.count("camera_topic") ? config.string_params.at("camera_topic") : "/" + config.frame_id;
    yaml_file_ = config.string_params.count("yaml_file") ? config.string_params.at("yaml_file") : "";

    if (!config.numeric_params.count("sigma"))
    {
        if (logger)
        {
            logger(LogMessage{LogLevel::Warn,
                              "Config",
                              "Using default measurement uncertainty for " + sensor_type.sensor_name + " '" +
                                  config.frame_id + "' due to missing parameter 'sigma'"});
        }
    }

    if (config.bool_params.count("rectified"))
    {
        intrinsics_.rectified = config.bool_params.at("rectified");
    }
    else
    {
        intrinsics_.rectified = false;
        if (logger)
        {
            logger(LogMessage{LogLevel::Warn,
                              "Config",
                              "Assuming unrectified image for " + sensor_type.sensor_name + " '" + config.frame_id +
                                  "' due to missing parameter 'rectified'"});
        }
    }
}

void Image2D::setCameraIntrinsics(CameraIntrinsics intrinsics) noexcept
{
    intrinsics.rectified = intrinsics_.rectified;
    camera_info_intrinsics_ = intrinsics;
    has_camera_info_ = true;

    if (intrinsics_initialized_)
    {
        return;
    }

    if (!intrinsics.rectified && (intrinsics.rect_projection_matrix - intrinsics.projectionMatrix()).norm() >
                                     1e-6 * std::max(1.0, intrinsics.k.norm()))
    {
        log(LogLevel::Warn,
            "Intrinsics",
            "camera_info of '" + frame_id_ +
                "' carries rectification geometry (P != [K|0]), which is ignored: the raw image is projected with K and D only");
    }
    initializeIntrinsics(intrinsics);
    log(LogLevel::Info, "Intrinsics", "Initialized intrinsics for '" + frame_id_ + "' from camera_info");
}

/// Intrinsics
void Image2D::addImportedMeasurement(const MeasurementIndex measurement_idx, Image2DMeasurement measurement) noexcept
{
    measurements_[measurement_idx].push_back(std::move(measurement));
}

bool Image2D::intrinsicsOptimizable() const noexcept
{
    return hasIntrinsics() && !intrinsics_.rectified;
}

bool Image2D::applyIntrinsicsOptimizeRequest(const std::string& camera_model,
                                             const bool optimize_k,
                                             const bool optimize_d) noexcept
{
    if (camera_model != "plumb_bob" && camera_model != "rational_polynomial")
    {
        log(LogLevel::Error, "Intrinsics", "Unknown camera model '" + camera_model + "' for '" + frame_id_ + "'");
        return false;
    }

    if ((optimize_k || optimize_d) && !intrinsicsOptimizable())
    {
        log(LogLevel::Error,
            "Intrinsics",
            "Cannot optimize intrinsics of '" + frame_id_ + "': rectified image or intrinsics unknown");
        optimize_intrinsics_k_ = false;
        optimize_intrinsics_d_ = false;
        return false;
    }

    if (camera_model != camera_model_)
    {
        if (camera_model == "plumb_bob" && intrinsics_.d.tail<3>().cwiseAbs().maxCoeff() > 0.0)
        {
            log(LogLevel::Warn,
                "Intrinsics",
                "Switching '" + frame_id_ + "' to plumb_bob zeroes the rational coefficients k4-k6");
            intrinsics_.d.tail<3>().setZero();
        }
        camera_model_ = camera_model;
    }

    optimize_intrinsics_k_ = optimize_k;
    optimize_intrinsics_d_ = optimize_d;
    return true;
}

bool Image2D::calibratedPreview(const cv::Mat& raw_image, cv::Mat& rectified) noexcept
{
    if (!hasIntrinsics() || raw_image.empty())
    {
        return false;
    }
    if (intrinsics_.rectified)
    {
        rectified = raw_image;
        return true;
    }

    const bool cache_valid = !rectify_map1_.empty() && rectify_cached_width_ == raw_image.cols &&
                             rectify_cached_height_ == raw_image.rows &&
                             (rectify_cached_k_ - intrinsics_.k).isZero(0.0) &&
                             (rectify_cached_d_ - intrinsics_.d).isZero(0.0);
    if (!cache_valid)
    {
        cv::Mat camera_matrix;
        cv::Mat distortion_coeffs;
        const Eigen::Matrix3d intrinsic_matrix = intrinsics_.intrinsicMatrix();
        cv::eigen2cv(intrinsic_matrix, camera_matrix);
        cv::eigen2cv(intrinsics_.d, distortion_coeffs);
        cv::initUndistortRectifyMap(camera_matrix,
                                    distortion_coeffs,
                                    cv::noArray(),
                                    camera_matrix,
                                    cv::Size(raw_image.cols, raw_image.rows),
                                    CV_16SC2,
                                    rectify_map1_,
                                    rectify_map2_);
        rectify_cached_k_ = intrinsics_.k;
        rectify_cached_d_ = intrinsics_.d;
        rectify_cached_width_ = raw_image.cols;
        rectify_cached_height_ = raw_image.rows;
    }

    cv::remap(raw_image, rectified, rectify_map1_, rectify_map2_, cv::INTER_LINEAR);
    return true;
}

bool Image2D::resetIntrinsics(const IntrinsicsResetMode mode) noexcept
{
    if (mode == IntrinsicsResetMode::CameraInfo)
    {
        if (!has_camera_info_)
        {
            log(LogLevel::Error, "Intrinsics", "No camera_info received yet for '" + frame_id_ + "'");
            return false;
        }
        initializeIntrinsics(camera_info_intrinsics_);
        log(LogLevel::Info, "Intrinsics", "Reset intrinsics of '" + frame_id_ + "' to camera_info");
        return true;
    }

    CameraIntrinsics trivial;
    if (!trivialIntrinsics(trivial))
    {
        return false;
    }
    initializeIntrinsics(trivial);
    log(LogLevel::Info, "Intrinsics", "Reset intrinsics of '" + frame_id_ + "' to trivial initialization");
    return true;
}

CameraIntrinsicsStateData Image2D::intrinsicsState() const noexcept
{
    CameraIntrinsicsStateData state;
    state.frame_id = frame_id_;
    state.optimizable = intrinsicsOptimizable();
    state.optimize_k = optimize_intrinsics_k_;
    state.optimize_d = optimize_intrinsics_d_;
    state.num_handheld_snapshots = 0;
    state.sigma_k = sigma_k_;
    state.sigma_d = sigma_d_;

    state.current.camera_model = camera_model_;
    for (int i = 0; i < 4; ++i)
    {
        state.current.k[i] = intrinsics_.k(i);
    }
    for (int i = 0; i < 8; ++i)
    {
        state.current.d[i] = intrinsics_.d(i);
    }
    return state;
}

/// Intrinsics helpers
bool Image2D::intrinsicsOptimizationActive() const noexcept
{
    return (optimize_intrinsics_k_ || optimize_intrinsics_d_) && intrinsicsOptimizable();
}

void Image2D::initializeIntrinsics(const CameraIntrinsics& intrinsics) noexcept
{
    intrinsics_ = intrinsics;
    if (!intrinsics_initialized_ || !intrinsics.d.tail<3>().isZero(0.0))
    {
        camera_model_ =
            intrinsics.d.tail<3>().isZero(0.0) ? std::string{"plumb_bob"} : std::string{"rational_polynomial"};
    }
    intrinsics_initialized_ = true;
}

bool Image2D::trivialIntrinsics(CameraIntrinsics& result) const noexcept
{
    double width = intrinsics_.img_width;
    double height = intrinsics_.img_height;
    if ((width <= 0.0 || height <= 0.0) && current_detections_ && !current_detections_->image.empty())
    {
        width = current_detections_->image.cols;
        height = current_detections_->image.rows;
    }
    if (width <= 0.0 || height <= 0.0)
    {
        log(LogLevel::Error,
            "Intrinsics",
            "Cannot trivially initialize '" + frame_id_ + "': image size unknown (no camera_info, no image yet)");
        return false;
    }

    double f0 = 0.0;
    if (focal_length_mm_ > 0.0 && pixel_size_um_ > 0.0)
    {
        f0 = focal_length_mm_ * 1000.0 / pixel_size_um_;
        if (fov_deg_ > 0.0)
        {
            log(LogLevel::Info,
                "Intrinsics",
                "Both focal_length_mm/pixel_size_um and fov_deg configured for '" + frame_id_ +
                    "', using focal_length_mm variant");
        }
    }
    else if (fov_deg_ > 0.0)
    {
        f0 = (width / 2.0) / (fov_deg_ * M_PI / 180.0 / 2.0);
    }
    else
    {
        log(LogLevel::Error,
            "Intrinsics",
            "Cannot trivially initialize '" + frame_id_ +
                "': set focal_length_mm+pixel_size_um or fov_deg in the sensor config");
        return false;
    }

    result = CameraIntrinsics{};
    result.rectified = false;
    result.img_width = width;
    result.img_height = height;
    result.full_width = width;
    result.full_height = height;
    result.k << f0, f0, width / 2.0, height / 2.0;
    return true;
}

/// Measurement
bool Image2D::takeCurrentMeasurement(const std::map<BoardID, Board>& boards,
                                     const MeasurementIndex measurement_idx,
                                     const double now_sec,
                                     const double max_measurement_age) noexcept
{
    if (!intrinsics_initialized_)
    {
        CameraIntrinsics trivial;
        if (trivialIntrinsics(trivial))
        {
            initializeIntrinsics(trivial);
            log(LogLevel::Warn,
                "Intrinsics",
                "No camera_info for '" + frame_id_ + "', trivially initialized intrinsics (fx=fy=" +
                    std::to_string(trivial.k(0)) + " px)");
        }
    }

    const bool ok = TypedSensor<Image2DMeasurement, Image2DDetections>::takeCurrentMeasurement(
        boards, measurement_idx, now_sec, max_measurement_age);
    if (ok)
    {
        measurements_[measurement_idx].back().image = current_detections_->image.clone();
    }
    return ok;
}

/// Calibration
void Image2D::extractUncertainties(NormalEquationsCovariance& covariance,
                                   ceres::Problem& optimization_problem) noexcept
{
    Sensor::extractUncertainties(covariance, optimization_problem);
    sigma_k_ = {};
    sigma_d_ = {};

    const double* k = intrinsics_.k.data();
    if (optimization_problem.HasParameterBlock(k) && !optimization_problem.IsParameterBlockConstant(const_cast<double*>(k)))
    {
        double covariance_block[16];
        if (covariance.getBlockInTangentSpace(k, k, covariance_block))
        {
            for (int i = 0; i < 4; i++)
            {
                sigma_k_[i] = std::sqrt(std::max(0.0, covariance_block[i * 4 + i]));
            }
        }
    }

    const double* d = intrinsics_.d.data();
    if (optimization_problem.HasParameterBlock(d) && !optimization_problem.IsParameterBlockConstant(const_cast<double*>(d)))
    {
        const int tangent_size = camera_model_ == "rational_polynomial" ? 8 : 5;
        std::vector<double> covariance_block(tangent_size * tangent_size);
        if (covariance.getBlockInTangentSpace(d, d, covariance_block.data()))
        {
            for (int i = 0; i < tangent_size; i++)
            {
                sigma_d_[i] = std::sqrt(std::max(0.0, covariance_block[i * tangent_size + i]));
            }
        }
    }
}

void Image2D::clearUncertainties() noexcept
{
    Sensor::clearUncertainties();
    sigma_k_ = {};
    sigma_d_ = {};
}

void Image2D::addParameterBlocks(ceres::Problem& optimization_problem,
                                 const bool set_sensor_pose_constant,
                                 const bool set_intrinsics_constant) noexcept
{
    Sensor::addParameterBlocks(optimization_problem, set_sensor_pose_constant, set_intrinsics_constant);

    if (!intrinsicsOptimizationActive())
    {
        return;
    }

    optimization_problem.AddParameterBlock(intrinsics_.k.data(), 4);
    optimization_problem.AddParameterBlock(intrinsics_.d.data(), 8);

    if (camera_model_ != "rational_polynomial")
    {
#if CERES_VERSION_MAJOR >= 2
        optimization_problem.SetManifold(intrinsics_.d.data(), new ceres::SubsetManifold(8, {5, 6, 7}));
#else
        optimization_problem.SetParameterization(intrinsics_.d.data(), new ceres::SubsetParameterization(8, {5, 6, 7}));
#endif
    }

    if (set_intrinsics_constant || !optimize_intrinsics_k_)
    {
        optimization_problem.SetParameterBlockConstant(intrinsics_.k.data());
    }
    if (set_intrinsics_constant || !optimize_intrinsics_d_)
    {
        optimization_problem.SetParameterBlockConstant(intrinsics_.d.data());
    }
}

MeasurementResidualBlocks Image2D::addResidualBlocks(ceres::Problem& optimization_problem,
                                                     std::map<BoardID, Board>& boards,
                                                     const bool solve) noexcept
{
    MeasurementResidualBlocks board_residual_block_ids;

    for (const auto& measurements_for_measidx_elem : measurements_)
    {
        const MeasurementIndex meas_idx = measurements_for_measidx_elem.first;
        const std::vector<Image2DMeasurement>& measurements_for_measidx = measurements_for_measidx_elem.second;

        std::vector<BoardResidualBlockIDs>& board_residual_block_ids_for_measidx = board_residual_block_ids[meas_idx];
        board_residual_block_ids_for_measidx.resize(measurements_for_measidx.size());

        for (std::size_t id = 0; id < measurements_for_measidx.size(); ++id)
        {
            const Image2DMeasurement& measurement_for_measidx = measurements_for_measidx[id];

            for (const auto& measurement_for_measidx_for_board_elem : measurement_for_measidx.detections)
            {
                const BoardID& board_id = measurement_for_measidx_for_board_elem.first;
                const Image2DBoardMeasurement& point_measurements = measurement_for_measidx_for_board_elem.second;

                if (solve && !useMeasurement(board_id, meas_idx, id))
                    continue;

                for (const auto& point_measurement_elem : point_measurements)
                {
                    const Image2DPointID& point_id = point_measurement_elem.first;
                    const TagMeasurement& point_measurement = point_measurement_elem.second;

                    ceres::ResidualBlockId residual_block_id{nullptr};
                    if (boards.count(board_id) > 0 && boards.at(board_id).poses_.count(meas_idx) > 0)
                    {
                        const Pose board_point_pose =
                            boards.at(board_id).config_.at(board_config_field_name_).at(point_id).pose;
                        const double point_size =
                            boards.at(board_id).config_.at(board_config_field_name_).at(point_id).size;
                        const Eigen::Isometry3d board_from_point =
                            Eigen::Translation3d(board_point_pose.translation) *
                            Eigen::Isometry3d(board_point_pose.rotation);

                        if (intrinsicsOptimizationActive())
                        {
                            residual_block_id = optimization_problem.AddResidualBlock(
                                new Image2DVariableIntrinsicsCostFunctor::CostFunction(
                                    new Image2DVariableIntrinsicsCostFunctor(
                                        point_size, point_measurement, board_from_point, sigma_pixel_)),
                                nullptr,
                                boards.at(board_id).poses_.at(meas_idx).translation.data(),
                                boards.at(board_id).poses_.at(meas_idx).rotation.coeffs().data(),
                                pose_.translation.data(),
                                pose_.rotation.coeffs().data(),
                                intrinsics_.k.data(),
                                intrinsics_.d.data());
                        }
                        else
                        {
                            residual_block_id = optimization_problem.AddResidualBlock(
                                new Image2DCostFunctor::CostFunction(new Image2DCostFunctor(
                                    point_size, point_measurement, board_from_point, intrinsics_, sigma_pixel_)),
                                nullptr,
                                boards.at(board_id).poses_.at(meas_idx).translation.data(),
                                boards.at(board_id).poses_.at(meas_idx).rotation.coeffs().data(),
                                pose_.translation.data(),
                                pose_.rotation.coeffs().data());
                        }
                    }

                    if (residual_block_id)
                    {
                        board_residual_block_ids_for_measidx[id][board_id].push_back(residual_block_id);
                    }
                }
            }
        }
    }

    return board_residual_block_ids;
}

SensorResidualData Image2D::evaluateResiduals(ceres::Problem& optimization_problem,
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

                Eigen::VectorXd r(residual_block_ids.size() * 4);
                const double sigma = sigma_pixel_;

                for (std::size_t i = 0; i < residual_block_ids.size(); ++i)
                {
                    r(i * 4 + 0) = std::sqrt(std::pow(residuals[i * 12 + 0] * sigma, 2) +
                                             std::pow(residuals[i * 12 + 1] * sigma, 2));
                    r(i * 4 + 1) = std::sqrt(std::pow(residuals[i * 12 + 3] * sigma, 2) +
                                             std::pow(residuals[i * 12 + 4] * sigma, 2));
                    r(i * 4 + 2) = std::sqrt(std::pow(residuals[i * 12 + 6] * sigma, 2) +
                                             std::pow(residuals[i * 12 + 7] * sigma, 2));
                    r(i * 4 + 3) = std::sqrt(std::pow(residuals[i * 12 + 9] * sigma, 2) +
                                             std::pow(residuals[i * 12 + 10] * sigma, 2));
                }

                sensor_residual_data.current.push_back(
                    ResidualData{measurementName(board_id, meas_idx, id), "px", 1.0, r});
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
            ResidualData{board_residuals_elem.first, "px", 1.0, board_residuals_elem.second});
    }
    return sensor_residual_data;
}

/// Queries
Pose Image2D::getZeroPose() noexcept
{
    Pose pose;
    pose.translation.z() = 1.0;
    return pose;
}

const std::string& Image2D::cameraTopic() const noexcept
{
    return camera_topic_;
}

std::optional<Pose> Image2D::getBoardPoseFromLastMeasurement(const BoardID& board_id,
                                                             const BoardConfig& board_config) const noexcept
{
    if (!hasIntrinsics())
        return std::nullopt;

    if (measurements_.empty() || measurements_.rbegin()->second.empty() ||
        !measurements_.rbegin()->second.back().detections.count(board_id))
    {
        return std::nullopt;
    }
    const Image2DBoardMeasurement& point_measurements = measurements_.rbegin()->second.back().detections.at(board_id);

    std::vector<cv::Point3f> object_points_cv;
    std::vector<cv::Point2f> image_points_cv;
    for (const auto& point_measurement_elem : point_measurements)
    {
        const Image2DPointID& point_id = point_measurement_elem.first;
        const TagMeasurement& point_measurement = point_measurement_elem.second;

        const Pose board_point_position = board_config.at(board_config_field_name_).at(point_id).pose;
        const Eigen::Isometry3d board_from_point =
            Eigen::Translation3d(board_point_position.translation) * Eigen::Isometry3d(board_point_position.rotation);
        const double half_point_size = board_config.at(board_config_field_name_).at(point_id).size / 2.;

        for (int i = 0; i < 4; i++)
        {
            image_points_cv.emplace_back(point_measurement[i].x(), point_measurement[i].y());

            Eigen::Vector3d point_corner_position;

            switch (i)
            {
                case 0:
                    point_corner_position = Eigen::Vector3d(-half_point_size, -half_point_size, 0.0);
                    break;

                case 1:
                    point_corner_position = Eigen::Vector3d(+half_point_size, -half_point_size, 0.0);
                    break;

                case 2:
                    point_corner_position = Eigen::Vector3d(+half_point_size, +half_point_size, 0.0);
                    break;

                case 3:
                default:
                    point_corner_position = Eigen::Vector3d(-half_point_size, +half_point_size, 0.0);
                    break;
            }

            const Eigen::Vector3d board_point_position = board_from_point * point_corner_position;
            object_points_cv.emplace_back(board_point_position.x(), board_point_position.y(), board_point_position.z());
        }
    }

    cv::Mat camera_matrix;
    cv::Mat dist_coeffs;
    const Eigen::Matrix3d intrinsic_matrix = intrinsics_.intrinsicMatrix();
    cv::eigen2cv(intrinsic_matrix, camera_matrix);
    cv::eigen2cv(intrinsics_.d, dist_coeffs);

    cv::Mat rvec_cv;
    cv::Mat tvec_cv;
    const bool success = cv::solvePnP(
        object_points_cv, image_points_cv, camera_matrix, dist_coeffs, rvec_cv, tvec_cv, false, cv::SOLVEPNP_ITERATIVE);

    if (!success)
    {
        return std::nullopt;
    }

    Eigen::Vector3f tvec;
    cv::Mat R_cv;
    cv::Rodrigues(rvec_cv, R_cv);

    cv::cv2eigen(tvec_cv, tvec);
    Eigen::Matrix3d R;
    cv::cv2eigen(R_cv, R);

    Pose result_pose;
    result_pose.translation = tvec.cast<double>();
    result_pose.rotation = Eigen::Quaterniond(R);
    result_pose.rotation.normalize();

    return result_pose;
}

std::map<BoardID, std::size_t> Image2D::lastMeasurementDetectionCounts() const noexcept
{
    std::map<BoardID, std::size_t> detection_counts;
    if (measurements_.empty())
    {
        return detection_counts;
    }

    const Image2DMeasurement& last_measurement = measurements_.rbegin()->second.back();
    for (const auto& board_measurement_elem : last_measurement.detections)
    {
        const std::size_t num_detections = board_measurement_elem.second.size() * 4;
        if (num_detections >= 4)
        {
            detection_counts[board_measurement_elem.first] = num_detections;
        }
    }

    return detection_counts;
}

/// Visualization
template<>
std::vector<VisualizationMarker> TypedSensor<Image2DMeasurement, Image2DDetections>::measurementVisualizationMarkers(
    const std::map<BoardID, Board>&, int, int, std::size_t) const noexcept
{
    return {};
}

std::vector<VisualizationMarker>
Image2D::expectedVisualizationMarkers(const std::map<BoardID, Board>& boards,
                                      const int measurement_idx_to_debug) const noexcept
{
    std::vector<VisualizationMarker> markers = Sensor::expectedVisualizationMarkers(boards, measurement_idx_to_debug);
    for (VisualizationMarker& marker : markers)
        marker.scale.z() = 0.01;
    return markers;
}

std::optional<DebugImageData> Image2D::debugImage(const std::map<BoardID, Board>& boards,
                                                  int measurement_idx_to_debug,
                                                  int measurement_id_to_debug,
                                                  const std::size_t num_board_poses,
                                                  const bool show_camera_image_in_debug_image,
                                                  const bool show_error_lines,
                                                  const bool show_pred_corner_points,
                                                  const bool show_measured_corner_points,
                                                  const bool show_all_measurements,
                                                  const VisualizationColor& measurement_color,
                                                  const VisualizationColor& prediction_color,
                                                  const VisualizationColor& accumulated_color,
                                                  const VisualizationColor& error_color) const noexcept
{
    if (!hasIntrinsics())
        return std::nullopt;

    const std::function<cv::Scalar(const VisualizationColor&)> toCvColor = [](const VisualizationColor& c)
    { return cv::Scalar(c.blue * 255, c.green * 255, c.red * 255); };

    cv::Mat result_img(cv::Size(intrinsics_.img_width, intrinsics_.img_height), CV_8UC3);
    result_img.setTo(cv::Scalar(128, 128, 128));

    int measurement_idx = std::min(measurement_idx_to_debug, int(num_board_poses) - 1);
    if (measurement_idx == -1)
    {
        measurement_idx = num_board_poses - 1;
    }

    if (!measurements_.empty())
    {
        if (measurement_idx >= 0 && measurements_.count(measurement_idx))
        {
            const std::vector<Image2DMeasurement>& measurements_for_measidx = measurements_.at(measurement_idx);

            int measurement_id = std::min(measurement_id_to_debug, int(measurements_for_measidx.size()) - 1);
            if (measurement_id == -1)
            {
                measurement_id = measurements_for_measidx.size() - 1;
            }

            const bool has_valid_measurement_id =
                measurement_id >= 0 && static_cast<std::size_t>(measurement_id) < measurements_for_measidx.size();

            if (show_camera_image_in_debug_image && has_valid_measurement_id &&
                (!measurements_for_measidx[measurement_id].image.empty()))
            {
                result_img = measurements_for_measidx[measurement_id].image.clone();
            }

            const Image2DMeasurement& measurement = measurements_for_measidx[measurement_id];
            for (const auto& board_measurement_elem : measurement.detections)
            {
                const BoardID& board_id = board_measurement_elem.first;
                const Image2DBoardMeasurement& tag_measurements = board_measurement_elem.second;

                if (!boards.count(board_id) || !boards.at(board_id).poses_.count(measurement_idx))
                {
                    continue;
                }

                for (const auto& tag_measurements_elem : tag_measurements)
                {
                    const TagMeasurement& tag_measurement = tag_measurements_elem.second;
                    const Pose tag_pose =
                        boards.at(board_id).config_.at(board_config_field_name_).at(tag_measurements_elem.first).pose;
                    const double tag_size =
                        boards.at(board_id).config_.at(board_config_field_name_).at(tag_measurements_elem.first).size;

                    std::array<std::pair<cv::Point, cv::Point>, 4> pts;

                    for (int i = 0; i < 4; i++)
                    {
                        Eigen::Vector3d tag_corner_position;
                        const double half_tag_size = tag_size / 2.0;

                        switch (i)
                        {
                            case 0:
                                tag_corner_position = Eigen::Vector3d(-half_tag_size, -half_tag_size, 0.0);
                                break;

                            case 1:
                                tag_corner_position = Eigen::Vector3d(+half_tag_size, -half_tag_size, 0.0);
                                break;

                            case 2:
                                tag_corner_position = Eigen::Vector3d(+half_tag_size, +half_tag_size, 0.0);
                                break;

                            case 3:
                            default:
                                tag_corner_position = Eigen::Vector3d(-half_tag_size, +half_tag_size, 0.0);
                                break;
                        }

                        const Eigen::Isometry3d board_from_point =
                            Eigen::Translation3d(tag_pose.translation) * Eigen::Isometry3d(tag_pose.rotation);
                        const Eigen::Vector3d board_point_position = board_from_point * tag_corner_position;
                        const Eigen::Isometry3d ref_from_board =
                            Eigen::Translation3d(boards.at(board_id).poses_.at(measurement_idx).translation) *
                            Eigen::Isometry3d(boards.at(board_id).poses_.at(measurement_idx).rotation);
                        const Eigen::Vector3d camera_point = pose_.transform() * ref_from_board * board_point_position;

                        const Eigen::Vector2d predicted_img_pos =
                            Image2DCostFunctor::predictCornerPosition(camera_point, intrinsics_);
                        pts[i].first = cv::Point2i(predicted_img_pos.x(), predicted_img_pos.y());
                    }

                    int i = 0;
                    for (const Eigen::Vector2d& corner_measurement : tag_measurement)
                    {
                        pts[i].second = cv::Point2f(corner_measurement.x(), corner_measurement.y());
                        i++;
                    }

                    for (const std::pair<cv::Point, cv::Point>& p : pts)
                    {
                        if (show_error_lines)
                        {
                            cv::line(result_img, p.first, p.second, toCvColor(error_color), 2);
                        }

                        if (show_pred_corner_points)
                        {
                            cv::circle(result_img, p.first, 6, toCvColor(prediction_color), -1);
                            cv::circle(result_img, p.first, 7, cv::Scalar(0, 0, 0), 2);
                        }

                        if (show_measured_corner_points)
                        {
                            cv::circle(result_img, p.second, 6, toCvColor(measurement_color), -1);
                            cv::circle(result_img, p.second, 7, cv::Scalar(0, 0, 0), 2);
                        }
                    }
                }
            }
        }

        if (show_all_measurements)
        {
            for (const auto& measurements_for_measidx_elem : measurements_)
            {
                for (const Image2DMeasurement& measurement_for_measidx : measurements_for_measidx_elem.second)
                {
                    for (const auto& board_measurement_elem : measurement_for_measidx.detections)
                    {
                        for (const auto& tag_measurements_elem : board_measurement_elem.second)
                        {
                            for (const Eigen::Vector2d& corner_measurement : tag_measurements_elem.second)
                            {
                                cv::circle(
                                    result_img,
                                    cv::Point(std::round(corner_measurement.x()), std::round(corner_measurement.y())),
                                    5,
                                    toCvColor(accumulated_color),
                                    -1);

                                cv::circle(
                                    result_img,
                                    cv::Point(std::round(corner_measurement.x()), std::round(corner_measurement.y())),
                                    7,
                                    cv::Scalar(0, 0, 0),
                                    2);
                            }
                        }
                    }
                }
            }
        }
    }

    return DebugImageData{frame_id_, result_img};
}

/// Helpers
Eigen::Quaterniond Image2D::coordinateSystemRotationToVehicleCoordinates() const noexcept
{
    return Eigen::Quaterniond{-0.5, -0.5, 0.5, -0.5};
}

bool Image2D::hasIntrinsics() const noexcept
{
    return intrinsics_.img_width > 0 && intrinsics_.img_height > 0;
}

// BOOST_CLASS_EXPORT_IMPLEMENT(Image2D) is emitted in sensor_calib.cpp to keep the
// static guid_initializer in the same translation unit as loadFromFile.
