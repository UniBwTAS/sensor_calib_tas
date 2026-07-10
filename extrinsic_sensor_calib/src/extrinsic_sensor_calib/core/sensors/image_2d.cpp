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
#include "sensor_registry.h"

#include "image_2d.h"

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
    static Eigen::Matrix<T, 2, 1> unrectifyPoint(const Eigen::Matrix<T, 2, 1>& uv_rect,
                                                 const CameraIntrinsics& camera_intrinsics)
    {
        const T fx = static_cast<T>(camera_intrinsics.projection_matrix(0, 0));
        const T fy = static_cast<T>(camera_intrinsics.projection_matrix(1, 1));
        const T cx = static_cast<T>(camera_intrinsics.projection_matrix(0, 2));
        const T cy = static_cast<T>(camera_intrinsics.projection_matrix(1, 2));
        const T Tx = static_cast<T>(camera_intrinsics.projection_matrix(0, 3));
        const T Ty = static_cast<T>(camera_intrinsics.projection_matrix(1, 3));
        const T k1 = static_cast<T>(camera_intrinsics.distortion_parameters(0));
        const T k2 = static_cast<T>(camera_intrinsics.distortion_parameters(1));
        const T p1 = static_cast<T>(camera_intrinsics.distortion_parameters(2));
        const T p2 = static_cast<T>(camera_intrinsics.distortion_parameters(3));
        const T k3 = static_cast<T>(camera_intrinsics.distortion_parameters(4));
        const T k4 = static_cast<T>(camera_intrinsics.rational_denominator(0));
        const T k5 = static_cast<T>(camera_intrinsics.rational_denominator(1));
        const T k6 = static_cast<T>(camera_intrinsics.rational_denominator(2));

        T x = (uv_rect.x() - cx - Tx) / fx;
        T y = (uv_rect.y() - cy - Ty) / fy;
        T X = camera_intrinsics.rectification_matrix(0, 0) * x + camera_intrinsics.rectification_matrix(1, 0) * y +
              camera_intrinsics.rectification_matrix(2, 0);
        T Y = camera_intrinsics.rectification_matrix(0, 1) * x + camera_intrinsics.rectification_matrix(1, 1) * y +
              camera_intrinsics.rectification_matrix(2, 1);
        T W = camera_intrinsics.rectification_matrix(0, 2) * x + camera_intrinsics.rectification_matrix(1, 2) * y +
              camera_intrinsics.rectification_matrix(2, 2);
        T xp = X / W;
        T yp = Y / W;
        T r2 = xp * xp + yp * yp;
        T r4 = r2 * r2;
        T r6 = r4 * r2;
        T a1 = static_cast<T>(2) * xp * yp;
        T barrel_correction = (static_cast<T>(1) + k1 * r2 + k2 * r4 + k3 * r6) /
                              (static_cast<T>(1) + k4 * r2 + k5 * r4 + k6 * r6);
        T xpp = xp * barrel_correction + p1 * a1 + p2 * (r2 + static_cast<T>(2) * (xp * xp));
        T ypp = yp * barrel_correction + p1 * (r2 + static_cast<T>(2) * (yp * yp)) + p2 * a1;
        return Eigen::Matrix<T, 2, 1>(
            xpp * camera_intrinsics.intrinsic_matrix(0, 0) + camera_intrinsics.intrinsic_matrix(0, 2),
            ypp * camera_intrinsics.intrinsic_matrix(1, 1) + camera_intrinsics.intrinsic_matrix(1, 2));
    }

    template<typename T>
    static Eigen::Matrix<T, 2, 1> predictCornerPosition(const Eigen::Matrix<T, 3, 1>& camera_point,
                                                        const CameraIntrinsics& camera_intrinsics) noexcept
    {
        Eigen::Matrix<T, 2, 1> uv_rect =
            (camera_intrinsics.projection_matrix * camera_point.homogeneous()).hnormalized();

        if (camera_intrinsics.rectified)
        {
            return uv_rect;
        }

        return unrectifyPoint(uv_rect, camera_intrinsics);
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

    camera_topic_ =
        config.string_params.count("camera_topic") ? config.string_params.at("camera_topic") : "/" + config.frame_id;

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
    intrinsics_ = intrinsics;
}

/// Measurement
bool Image2D::takeCurrentMeasurement(const std::map<BoardID, Board>& boards,
                                     const MeasurementIndex measurement_idx,
                                     const double now_sec,
                                     const double max_measurement_age) noexcept
{
    const bool ok = TypedSensor<Image2DMeasurement, Image2DDetections>::takeCurrentMeasurement(
        boards, measurement_idx, now_sec, max_measurement_age);
    if (ok)
    {
        measurements_[measurement_idx].back().image = current_detections_->image.clone();
    }
    return ok;
}

/// Calibration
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
                        residual_block_id = optimization_problem.AddResidualBlock(
                            new Image2DCostFunctor::CostFunction(new Image2DCostFunctor(
                                boards.at(board_id).config_.at(board_config_field_name_).at(point_id).size,
                                point_measurement,
                                Eigen::Translation3d(board_point_pose.translation) *
                                    Eigen::Isometry3d(board_point_pose.rotation),
                                intrinsics_,
                                sigma_pixel_)),
                            nullptr,
                            boards.at(board_id).poses_.at(meas_idx).translation.data(),
                            boards.at(board_id).poses_.at(meas_idx).rotation.coeffs().data(),
                            pose_.translation.data(),
                            pose_.rotation.coeffs().data());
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
    cv::eigen2cv(intrinsics_.intrinsic_matrix, camera_matrix);
    cv::eigen2cv(intrinsics_.distortion_parameters, dist_coeffs);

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
