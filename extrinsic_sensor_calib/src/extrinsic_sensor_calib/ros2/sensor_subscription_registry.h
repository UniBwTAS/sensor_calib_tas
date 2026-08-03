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
#include <memory>
#include <vector>

#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#if __has_include(<image_geometry/pinhole_camera_model.hpp>)
#include <image_geometry/pinhole_camera_model.hpp>
#else
#include <image_geometry/pinhole_camera_model.h>
#endif

#include <opencv2/core/eigen.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <apriltags_msgs/msg/april_tag_detections.hpp>
#include <sensor_calib_msgs/msg/cartesian_point_measurements.hpp>
#include <sensor_calib_msgs/msg/polar_point_measurements.hpp>

#include "../core/sensor_calib.h"
#include "../core/sensors/cartesian_3d.h"
#include "../core/sensors/image_2d.h"
#include "../core/sensors/polar_3d.h"

// While the calibration preview is active, the raw camera stream is rectified live and
// republished on <camera_topic>/calibrated/{image,camera_info} so the point cloud can be
// projected into the camera image (e.g. rviz camera display) to check the calibration.
inline void createCalibratedPreviewSubscription(const rclcpp::Node::SharedPtr& node,
                                                SensorCalib& core,
                                                const FrameID& frame_id,
                                                const std::string& image_topic,
                                                std::vector<rclcpp::SubscriptionBase::SharedPtr>& out) noexcept
{
    Image2D* typed = dynamic_cast<Image2D*>(core.sensors_.at(frame_id).get());
    if (typed == nullptr || typed->cameraTopic().empty() || image_topic.empty())
        return;

    const auto calibrated_image_pub = node->create_publisher<sensor_msgs::msg::Image>(
        typed->cameraTopic() + "/calibrated/image", rclcpp::SensorDataQoS().keep_last(1));
    const auto calibrated_info_pub = node->create_publisher<sensor_msgs::msg::CameraInfo>(
        typed->cameraTopic() + "/calibrated/camera_info", rclcpp::SensorDataQoS().keep_last(1));

    out.push_back(node->create_subscription<sensor_msgs::msg::Image>(
        image_topic,
        rclcpp::SensorDataQoS().keep_last(1),
        [typed, frame_id, calibrated_image_pub, calibrated_info_pub](const sensor_msgs::msg::Image::ConstSharedPtr msg)
        {
            const std::string encoding = (msg->encoding == sensor_msgs::image_encodings::BGR8 ||
                                          msg->encoding == sensor_msgs::image_encodings::RGB8 ||
                                          msg->encoding == sensor_msgs::image_encodings::MONO8 ||
                                          msg->encoding == sensor_msgs::image_encodings::MONO16)
                                             ? msg->encoding
                                             : std::string(sensor_msgs::image_encodings::BGR8);
            cv::Mat rectified;
            if (!typed->calibratedPreview(cv_bridge::toCvCopy(msg, encoding)->image, rectified))
            {
                return;
            }
            std_msgs::msg::Header header = msg->header;
            header.frame_id = frame_id;
            calibrated_image_pub->publish(*cv_bridge::CvImage(header, encoding, rectified).toImageMsg());

            const CameraIntrinsics& intrinsics = typed->intrinsics_;
            sensor_msgs::msg::CameraInfo camera_info;
            camera_info.header = header;
            const Eigen::Matrix<double, 3, 4> projection_matrix = intrinsics.projectionMatrix();
            camera_info.width = static_cast<uint32_t>(rectified.cols);
            camera_info.height = static_cast<uint32_t>(rectified.rows);
            camera_info.distortion_model = typed->camera_model_;
            camera_info.d.assign(typed->camera_model_ == "rational_polynomial" ? 8 : 5, 0.0);
            for (int row = 0; row < 3; row++)
            {
                for (int col = 0; col < 3; col++)
                {
                    camera_info.k[row * 3 + col] = projection_matrix(row, col);
                    camera_info.r[row * 3 + col] = row == col ? 1.0 : 0.0;
                }
                for (int col = 0; col < 4; col++)
                {
                    camera_info.p[row * 4 + col] = projection_matrix(row, col);
                }
            }
            calibrated_info_pub->publish(camera_info);
        }));
}

inline void createImageSubscription(const rclcpp::Node::SharedPtr& node,
                                    SensorCalib& core,
                                    const FrameID& frame_id,
                                    const std::string& detector_topic,
                                    const std::function<void()>& on_detection_updated,
                                    std::vector<rclcpp::SubscriptionBase::SharedPtr>& out) noexcept
{
    Image2D* typed = dynamic_cast<Image2D*>(core.sensors_.at(frame_id).get());
    if (typed == nullptr)
        return;

    out.push_back(node->create_subscription<apriltags_msgs::msg::AprilTagDetections>(
        detector_topic,
        rclcpp::QoS(1).reliable(),
        [typed, &core, frame_id, on_detection_updated](const apriltags_msgs::msg::AprilTagDetections::ConstSharedPtr msg)
        {
            Image2DDetections detections;
            detections.stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
            for (const apriltags_msgs::msg::AprilTag& tag : msg->detections)
                for (int i = 0; i < 4; i++)
                    detections.detections[tag.id][i] = Eigen::Vector2d(tag.corners_px[i].x, tag.corners_px[i].y);
            const sensor_msgs::msg::Image::SharedPtr input_image_msg =
                std::make_shared<sensor_msgs::msg::Image>(msg->input_image);
            detections.image = cv_bridge::toCvCopy(input_image_msg, msg->input_image.encoding)->image;
            typed->setDetections(detections);
            on_detection_updated();
        }));

    out.push_back(node->create_subscription<sensor_msgs::msg::CameraInfo>(
        typed->cameraTopic() + "/camera_info",
        rclcpp::SensorDataQoS().keep_last(1),
        [typed, frame_id](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
        {
            if (msg->binning_x > 1 || msg->binning_y > 1)
            {
                RCLCPP_WARN_ONCE(rclcpp::get_logger("extrinsic_sensor_calib"), "camera_info of '%s' uses binning, which is not supported: ignored", frame_id.c_str());
                return;
            }
            image_geometry::PinholeCameraModel camera_model;
            camera_model.fromCameraInfo(*msg);
            CameraIntrinsics intrinsics;
            intrinsics.img_width = camera_model.rawRoi().size().width;
            intrinsics.img_height = camera_model.rawRoi().size().height;
            intrinsics.full_width = camera_model.fullResolution().width;
            intrinsics.full_height = camera_model.fullResolution().height;
            intrinsics.roi_x_offset = camera_model.rawRoi().x;
            intrinsics.roi_y_offset = camera_model.rawRoi().y;
            const cv::Matx33d intrinsic_matrix = camera_model.intrinsicMatrix();
            intrinsics.k << intrinsic_matrix(0, 0), intrinsic_matrix(1, 1), intrinsic_matrix(0, 2),
                intrinsic_matrix(1, 2);
            cv::cv2eigen(camera_model.projectionMatrix(), intrinsics.rect_projection_matrix);
            const int num_distortion = std::min<int>(static_cast<int>(msg->d.size()), 8);
            for (int i = 0; i < num_distortion; i++)
            {
                intrinsics.d(i) = msg->d[i];
            }
            typed->setCameraIntrinsics(intrinsics);
        }));
}

inline void createCartesianSubscription(const rclcpp::Node::SharedPtr& node,
                                        SensorCalib& core,
                                        const FrameID& frame_id,
                                        const std::string& detector_topic,
                                        const std::function<void()>& on_detection_updated,
                                        std::vector<rclcpp::SubscriptionBase::SharedPtr>& out) noexcept
{
    Cartesian3D* typed = dynamic_cast<Cartesian3D*>(core.sensors_.at(frame_id).get());
    if (typed == nullptr)
        return;

    out.push_back(node->create_subscription<sensor_calib_msgs::msg::CartesianPointMeasurements>(
        detector_topic,
        rclcpp::SensorDataQoS().keep_last(1),
        [typed, &core, frame_id, on_detection_updated](
            const sensor_calib_msgs::msg::CartesianPointMeasurements::ConstSharedPtr msg)
        {
            Cartesian3DDetections detections;
            detections.stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
            for (const sensor_calib_msgs::msg::CartesianPointMeasurement& measured_point : msg->measured_points)
                detections.detections[std::to_string(measured_point.id)] =
                    CartesianCoordinate(measured_point.point.x, measured_point.point.y, measured_point.point.z);
            typed->setDetections(detections);
            on_detection_updated();
        }));
}

inline void createPolarSubscription(const rclcpp::Node::SharedPtr& node,
                                    SensorCalib& core,
                                    const FrameID& frame_id,
                                    const std::string& detector_topic,
                                    const std::function<void()>& on_detection_updated,
                                    std::vector<rclcpp::SubscriptionBase::SharedPtr>& out) noexcept
{
    Polar3D* typed = dynamic_cast<Polar3D*>(core.sensors_.at(frame_id).get());
    if (typed == nullptr)
        return;

    out.push_back(node->create_subscription<sensor_calib_msgs::msg::PolarPointMeasurements>(
        detector_topic,
        rclcpp::SensorDataQoS().keep_last(1),
        [typed, &core, frame_id, on_detection_updated](
            const sensor_calib_msgs::msg::PolarPointMeasurements::ConstSharedPtr msg)
        {
            Polar3DDetections detections;
            detections.stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
            for (const sensor_calib_msgs::msg::PolarPointMeasurement& measured_point : msg->measured_points)
                detections.detections[std::to_string(measured_point.id)] =
                    PolarCoordinate(measured_point.range, measured_point.azimuth, measured_point.elevation);
            typed->setDetections(detections);
            on_detection_updated();
        }));
}

inline void createRos2SensorSubscription(const rclcpp::Node::SharedPtr& node,
                                         SensorCalib& core,
                                         const FrameID& frame_id,
                                         const std::string& detector_topic,
                                         const Sensor& sensor,
                                         const std::function<void()>& on_detection_updated,
                                         std::vector<rclcpp::SubscriptionBase::SharedPtr>& out) noexcept
{
    if (dynamic_cast<const Image2D*>(&sensor) != nullptr)
        return createImageSubscription(node, core, frame_id, detector_topic, on_detection_updated, out);
    if (dynamic_cast<const Cartesian3D*>(&sensor) != nullptr)
        return createCartesianSubscription(node, core, frame_id, detector_topic, on_detection_updated, out);
    if (dynamic_cast<const Polar3D*>(&sensor) != nullptr)
        return createPolarSubscription(node, core, frame_id, detector_topic, on_detection_updated, out);
}
