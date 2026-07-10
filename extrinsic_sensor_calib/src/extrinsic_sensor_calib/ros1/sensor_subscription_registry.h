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
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_geometry/pinhole_camera_model.h>
#include <opencv2/core/eigen.hpp>
#include <ros/ros.h>

#include <sensor_msgs/CameraInfo.h>

#include <apriltags_msgs/AprilTagDetections.h>
#include <sensor_calib_msgs/CartesianPointMeasurements.h>
#include <sensor_calib_msgs/PolarPointMeasurements.h>

#include "../core/sensor_calib.h"
#include "../core/sensors/cartesian_3d.h"
#include "../core/sensors/image_2d.h"
#include "../core/sensors/polar_3d.h"

inline void createImageSubscription(ros::NodeHandle& nh,
                                    SensorCalib& core,
                                    const FrameID& frame_id,
                                    const std::string& detector_topic,
                                    const std::function<void()>& on_detection_updated,
                                    std::vector<ros::Subscriber>& out) noexcept
{
    Image2D* typed = dynamic_cast<Image2D*>(core.sensors_.at(frame_id).get());
    if (typed == nullptr)
        return;

    out.push_back(nh.subscribe<apriltags_msgs::AprilTagDetections>(
        detector_topic,
        1,
        [typed, &core, frame_id, on_detection_updated](const apriltags_msgs::AprilTagDetections::ConstPtr& msg)
        {
            Image2DDetections detections;
            detections.stamp_sec = msg->header.stamp.toSec();
            for (const apriltags_msgs::AprilTag& tag : msg->detections)
                for (int i = 0; i < 4; i++)
                    detections.detections[tag.id][i] = Eigen::Vector2d(tag.corners_px[i].x, tag.corners_px[i].y);
            detections.image = cv_bridge::toCvShare(msg->input_image, msg)->image.clone();
            typed->setDetections(detections);
            on_detection_updated();
        }));

    out.push_back(nh.subscribe<sensor_msgs::CameraInfo>(
        typed->cameraTopic() + "/camera_info",
        1,
        [typed](const sensor_msgs::CameraInfo::ConstPtr& msg)
        {
            image_geometry::PinholeCameraModel camera_model;
            camera_model.fromCameraInfo(*msg);
            CameraIntrinsics intrinsics;
            intrinsics.img_width = camera_model.rawRoi().size().width;
            intrinsics.img_height = camera_model.rawRoi().size().height;
            cv::cv2eigen(camera_model.intrinsicMatrix(), intrinsics.intrinsic_matrix);
            cv::cv2eigen(camera_model.projectionMatrix(), intrinsics.projection_matrix);
            cv::cv2eigen(camera_model.rotationMatrix(), intrinsics.rectification_matrix);
            intrinsics.distortion_parameters(0) = camera_model.distortionCoeffs().at<double>(0);
            intrinsics.distortion_parameters(1) = camera_model.distortionCoeffs().at<double>(1);
            intrinsics.distortion_parameters(2) = camera_model.distortionCoeffs().at<double>(2);
            intrinsics.distortion_parameters(3) = camera_model.distortionCoeffs().at<double>(3);
            intrinsics.distortion_parameters(4) = camera_model.distortionCoeffs().at<double>(4);
            if (camera_model.distortionCoeffs().total() >= 8)
            {
                intrinsics.rational_denominator(0) = camera_model.distortionCoeffs().at<double>(5);
                intrinsics.rational_denominator(1) = camera_model.distortionCoeffs().at<double>(6);
                intrinsics.rational_denominator(2) = camera_model.distortionCoeffs().at<double>(7);
            }
            typed->setCameraIntrinsics(intrinsics);
        }));
}

inline void createCartesianSubscription(ros::NodeHandle& nh,
                                        SensorCalib& core,
                                        const FrameID& frame_id,
                                        const std::string& detector_topic,
                                        const std::function<void()>& on_detection_updated,
                                        std::vector<ros::Subscriber>& out) noexcept
{
    Cartesian3D* typed = dynamic_cast<Cartesian3D*>(core.sensors_.at(frame_id).get());
    if (typed == nullptr)
        return;

    out.push_back(nh.subscribe<sensor_calib_msgs::CartesianPointMeasurements>(
        detector_topic,
        1,
        [typed, &core, frame_id, on_detection_updated](
            const sensor_calib_msgs::CartesianPointMeasurements::ConstPtr& msg)
        {
            Cartesian3DDetections detections;
            detections.stamp_sec = msg->header.stamp.toSec();
            for (const sensor_calib_msgs::CartesianPointMeasurement& measured_point : msg->measured_points)
                detections.detections[std::to_string(measured_point.id)] =
                    CartesianCoordinate(measured_point.point.x, measured_point.point.y, measured_point.point.z);
            typed->setDetections(detections);
            on_detection_updated();
        }));
}

inline void createPolarSubscription(ros::NodeHandle& nh,
                                    SensorCalib& core,
                                    const FrameID& frame_id,
                                    const std::string& detector_topic,
                                    const std::function<void()>& on_detection_updated,
                                    std::vector<ros::Subscriber>& out) noexcept
{
    Polar3D* typed = dynamic_cast<Polar3D*>(core.sensors_.at(frame_id).get());
    if (typed == nullptr)
        return;

    out.push_back(nh.subscribe<sensor_calib_msgs::PolarPointMeasurements>(
        detector_topic,
        1,
        [typed, &core, frame_id, on_detection_updated](const sensor_calib_msgs::PolarPointMeasurements::ConstPtr& msg)
        {
            Polar3DDetections detections;
            detections.stamp_sec = msg->header.stamp.toSec();
            for (const sensor_calib_msgs::PolarPointMeasurement& measured_point : msg->measured_points)
                detections.detections[std::to_string(measured_point.id)] =
                    PolarCoordinate(measured_point.range, measured_point.azimuth, measured_point.elevation);
            typed->setDetections(detections);
            on_detection_updated();
        }));
}

inline void createRos1SensorSubscription(ros::NodeHandle& nh,
                                         SensorCalib& core,
                                         const FrameID& frame_id,
                                         const std::string& detector_topic,
                                         const Sensor& sensor,
                                         const std::function<void()>& on_detection_updated,
                                         std::vector<ros::Subscriber>& out) noexcept
{
    if (dynamic_cast<const Image2D*>(&sensor) != nullptr)
        return createImageSubscription(nh, core, frame_id, detector_topic, on_detection_updated, out);
    if (dynamic_cast<const Cartesian3D*>(&sensor) != nullptr)
        return createCartesianSubscription(nh, core, frame_id, detector_topic, on_detection_updated, out);
    if (dynamic_cast<const Polar3D*>(&sensor) != nullptr)
        return createPolarSubscription(nh, core, frame_id, detector_topic, on_detection_updated, out);
}
