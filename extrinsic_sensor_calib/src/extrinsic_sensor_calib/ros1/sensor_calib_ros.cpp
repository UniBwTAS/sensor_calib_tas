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
#include <cmath>
#include <limits>
#include <optional>

#include <XmlRpcException.h>
#include <XmlRpcValue.h>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/TransformStamped.h>
#include <image_geometry/pinhole_camera_model.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <Eigen/Geometry>

#include <sensor_calib_msgs/DetectionStati.h>
#include <sensor_calib_msgs/EstimatedPoses.h>
#include <sensor_calib_msgs/MeasurementIndices.h>
#include <sensor_calib_msgs/ResidualGroup.h>
#include <sensor_calib_msgs/Residuals.h>

#include "../core/sensors/sensor_registry.h"
#include "sensor_subscription_registry.h"

#include "sensor_calib_ros.h"

SensorCalibROS::SensorCalibROS(ros::NodeHandle& nh) : nh_(nh)
{
    status_pub_ = nh_.advertise<std_msgs::String>("status", 10, true);

    std::map<FrameID, std::unique_ptr<Sensor>> sensors = loadSensorsFromConfig();
    const FrameID reference_frame_id = loadReferenceFrameId();
    if (!reference_frame_id.empty() && sensors.find(reference_frame_id) == sensors.end())
    {
        log(LogLevel::Fatal,
            "Config",
            "Reference frame '" + reference_frame_id + "' is not part of the configured sensors");
        publishStatusMsg("Invalid sensor config");
        ros::shutdown();
        std::exit(-1);
    }
    std::map<BoardID, Board> boards = loadBoardsFromParameters(sensors);
    core_ = SensorCalib(reference_frame_id, sensors, boards);

    bindCoreCallbacks();

    log(LogLevel::Info, "Config", "Loaded " + std::to_string(core_.boards_.size()) + " calibration targets");

    initPublishers();
    initSensorSubscriptions();
    initRequestSubscriptions();
    reconfigure_server_.setCallback(boost::bind(&SensorCalibROS::reconfigure, this, _1, _2));

    nh_.param("tf_init_attempts", tf_init_attempts_, 50);
    nh_.param("yaml_dir", yaml_dir_, std::string{});

    double auto_measure_interval = 1.0;
    nh_.param("automatic_measurements_interval", auto_measure_interval, 1.0);
    auto_measure_timer_ = nh_.createTimer(ros::Duration(auto_measure_interval),
                                          [this](const ros::TimerEvent&)
                                          {
                                              if (!auto_measure_active_)
                                              {
                                                  return;
                                              }
                                              core_.handleAutoMeasureTick(ros::Time::now().toSec());
                                              publishResults();
                                          });

    core_.initialize();
}

/// Inputs

void SensorCalibROS::measureRequest(const std_msgs::Bool::ConstPtr& new_board_pose) noexcept
{
    core_.handleMeasureRequest(new_board_pose->data, ros::Time::now().toSec());
}

void SensorCalibROS::removeLastMeasurementRequest(const std_msgs::Empty::ConstPtr&) noexcept
{
    core_.handleRemoveLastMeasurementRequest();
}

void SensorCalibROS::solveRequest(const std_msgs::Empty::ConstPtr&) noexcept
{
    core_.handleSolveRequest();
}

void SensorCalibROS::verifyRequest(const std_msgs::Empty::ConstPtr&) noexcept
{
    core_.handleVerifyRequest();
}

void SensorCalibROS::resetSensorPoseRequest(const sensor_calib_msgs::Reset::ConstPtr& msg) noexcept
{
    PoseResetMode mode = PoseResetMode::Initial;
    if (msg->mode == sensor_calib_msgs::Reset::MODE_ZERO)
    {
        mode = PoseResetMode::Zero;
    }
    else if (msg->mode == sensor_calib_msgs::Reset::MODE_CURRENT_TF)
    {
        mode = PoseResetMode::Current;
    }

    core_.handleSensorPoseResetRequest(msg->from_frame_id,
                                       msg->to_frame_id,
                                       mode,
                                       msg->reset_translation_x,
                                       msg->reset_translation_y,
                                       msg->reset_translation_z,
                                       msg->reset_rotation);
}

void SensorCalibROS::resetBoardPoseRequest(const sensor_calib_msgs::Reset::ConstPtr& msg) noexcept
{
    core_.handleBoardPoseResetRequest(msg->from_frame_id, msg->to_frame_id);
}

void SensorCalibROS::previewRequest(const std_msgs::Bool::ConstPtr& msg) noexcept
{
    core_.handlePreviewRequest(msg->data);
    preview_active_ = msg->data;
    updateCalibratedPreviewSubscriptions();
}

void SensorCalibROS::updateCalibratedPreviewSubscriptions() noexcept
{
    preview_image_subscribers_.clear();
    if (!preview_active_)
    {
        return;
    }
    for (const auto& sensor_elem : core_.sensors_)
    {
        if (!image_topics_.count(sensor_elem.first))
        {
            continue;
        }
        createCalibratedPreviewSubscription(
            nh_, core_, sensor_elem.first, image_topics_[sensor_elem.first], preview_image_subscribers_);
    }
}

void SensorCalibROS::updateUsedMeasurements(const sensor_calib_msgs::UseResiduals::ConstPtr& msg) noexcept
{
    for (const sensor_calib_msgs::UseResidual& residual : msg->use_residuals)
    {
        core_.handleMeasurementUsageRequest(residual.group, residual.name, residual.use);
    }
}

void SensorCalibROS::updateOptimizedSensorPoses(const sensor_calib_msgs::OptimizeSensorPoses::ConstPtr& msg) noexcept
{
    for (const sensor_calib_msgs::OptimizeSensorPose& pose_config : msg->optimize_sensor_poses)
    {
        core_.handleOptimizeSensorPoseRequest(pose_config.from_frame,
                                              pose_config.to_frame,
                                              pose_config.optimize_translation_x,
                                              pose_config.optimize_translation_y,
                                              pose_config.optimize_translation_z,
                                              pose_config.optimize_rotation);
    }
}

void SensorCalibROS::updateOptimizedIntrinsics(const sensor_calib_msgs::OptimizeIntrinsicsArray::ConstPtr& msg) noexcept
{
    for (const sensor_calib_msgs::OptimizeIntrinsics& camera : msg->cameras)
    {
        core_.handleOptimizeIntrinsicsRequest(
            camera.frame_id, camera.camera_model, camera.optimize_k, camera.optimize_d);
    }
}

void SensorCalibROS::resetIntrinsicsRequest(const sensor_calib_msgs::ResetIntrinsics::ConstPtr& msg) noexcept
{
    core_.handleResetIntrinsicsRequest(msg->frame_id,
                                       msg->mode == sensor_calib_msgs::ResetIntrinsics::MODE_CAMERA_INFO
                                           ? IntrinsicsResetMode::CameraInfo
                                           : IntrinsicsResetMode::Trivial);
}

void SensorCalibROS::computeUncertaintiesRequest(const std_msgs::Empty::ConstPtr&) noexcept
{
    core_.handleComputeUncertaintiesRequest();
    publishResults();
}

void SensorCalibROS::writeCameraInfoYamlRequest(const std_msgs::String::ConstPtr& msg) noexcept
{
    core_.writeCameraInfoYaml(msg->data.empty() ? yaml_dir_ : msg->data);
}

void SensorCalibROS::autoMeasureRequest(const std_msgs::Bool::ConstPtr& msg) noexcept
{
    auto_measure_active_ = msg->data;
    core_.intrinsics_changed_ = true;
    log(LogLevel::Info,
        "Measurement",
        auto_measure_active_ ? "Intrinsics auto-capture started" : "Intrinsics auto-capture stopped");
    core_.publishStatus(auto_measure_active_ ? "Intrinsics auto-capture started" : "Idle");
}

void SensorCalibROS::updateVisualizedMeasurement(const sensor_calib_msgs::MeasurementIndex::ConstPtr& msg) noexcept
{
    core_.handleVisualizedMeasurementRequest(msg->measurement_idx, msg->measurement_id);
}

void SensorCalibROS::saveToFileRequest(const std_msgs::String::ConstPtr& msg) noexcept
{
    core_.publishStatus("Saving '" + msg->data + "'...");
    if (core_.saveToFile(msg->data))
    {
        core_.publishStatus("Saved '" + msg->data + "'");
    }
    else
    {
        core_.publishStatus("Saving '" + msg->data + "' failed");
    }
}

void SensorCalibROS::loadFromFileRequest(const std_msgs::String::ConstPtr& msg) noexcept
{
    core_.publishStatus("Loading '" + msg->data + "'...");
    if (core_.loadFromFile(msg->data))
    {
        initSensorSubscriptions();
    }
}

/// Outputs

void SensorCalibROS::publishResults() noexcept
{
    const ros::Time now = ros::Time::now();
    // A backward sim-time jump (looping bag) makes rviz wipe its displays; re-send the cached results.
    if (now < last_publish_time_)
        core_.republishResults();
    last_publish_time_ = now;

    const SensorCalibPublishData publish_data = core_.publishResults();
    const std::string& reference_frame_id = publish_data.reference_frame_id;

    publishStatusMsg(publish_data.status_msg);

    if (publish_data.publish_residuals)
    {
        sensor_calib_msgs::Residuals current_residuals_msg;
        sensor_calib_msgs::Residuals overall_residuals_msg;
        current_residuals_msg.header.stamp = now;
        current_residuals_msg.header.frame_id = reference_frame_id;
        overall_residuals_msg.header.stamp = now;
        overall_residuals_msg.header.frame_id = reference_frame_id;

        for (const FramedResidualData& current_group : publish_data.residual_data.current)
        {
            current_residuals_msg.residual_groups.push_back(toResidualGroup(current_group));
        }
        for (const FramedResidualData& overall_group : publish_data.residual_data.overall)
        {
            overall_residuals_msg.residual_groups.push_back(toResidualGroup(overall_group));
        }

        residuals_pub_.publish(current_residuals_msg);
        overall_residuals_pub_.publish(overall_residuals_msg);
    }

    if (publish_data.publish_sensor_poses)
    {
        sensor_calib_msgs::EstimatedPoses sensor_poses_msg;

        for (const EstimatedPoseData& tf_sensor_pose : publish_data.tf_sensor_poses)
        {
            geometry_msgs::TransformStamped transform_stamped =
                toTransformStamped(reference_frame_id, tf_sensor_pose, now);
            static_transform_broadcaster_.sendTransform(transform_stamped);
        }

        for (const EstimatedPoseData& estimated_pose : publish_data.sensor_estimated_poses)
        {
            sensor_poses_msg.poses.push_back(toTransformStamped(reference_frame_id, estimated_pose, now));

            EstimatedPoseData pose_in_vehicle_coordinates = estimated_pose;
            pose_in_vehicle_coordinates.pose = estimated_pose.pose_in_vehicle_coordinate_system;
            sensor_poses_msg.poses_in_vehicle_coordinate_system.push_back(
                toTransformStamped(reference_frame_id, pose_in_vehicle_coordinates, now));

            sensor_calib_msgs::PoseUncertainty uncertainty_msg;
            uncertainty_msg.child_frame_id = estimated_pose.child_frame_id;
            for (std::size_t i = 0; i < 6; i++)
            {
                uncertainty_msg.sigma[i] = estimated_pose.sigma[i];
            }
            sensor_poses_msg.uncertainties.push_back(uncertainty_msg);
        }

        sensor_poses_pub_.publish(sensor_poses_msg);
    }

    if (publish_data.publish_board_poses)
    {
        sensor_calib_msgs::EstimatedPoses board_poses_msg;

        for (const EstimatedPoseData& estimated_pose : publish_data.board_estimated_poses)
        {
            board_poses_msg.poses.push_back(toTransformStamped(reference_frame_id, estimated_pose, now));
        }

        for (const geometry_msgs::TransformStamped& board_pose : board_poses_msg.poses)
        {
            static_transform_broadcaster_.sendTransform(board_pose);
        }

        board_poses_pub_.publish(board_poses_msg);
    }

    if (publish_data.publish_intrinsics)
    {
        sensor_calib_msgs::CameraIntrinsicsStates intrinsics_msg;
        intrinsics_msg.header.stamp = now;
        intrinsics_msg.header.frame_id = reference_frame_id;
        intrinsics_msg.auto_measure_active = auto_measure_active_;

        for (const CameraIntrinsicsStateData& state : publish_data.intrinsics_states)
        {
            sensor_calib_msgs::CameraIntrinsicsState state_msg;
            state_msg.frame_id = state.frame_id;
            state_msg.optimizable = state.optimizable;
            state_msg.optimize_k = state.optimize_k;
            state_msg.optimize_d = state.optimize_d;
            state_msg.num_handheld_snapshots = state.num_handheld_snapshots;
            state_msg.current.camera_model = state.current.camera_model;
            for (std::size_t i = 0; i < 4; i++)
            {
                state_msg.current.k[i] = state.current.k[i];
                state_msg.sigma_k[i] = state.sigma_k[i];
            }
            for (std::size_t i = 0; i < 8; i++)
            {
                state_msg.current.d[i] = state.current.d[i];
                state_msg.sigma_d[i] = state.sigma_d[i];
            }
            intrinsics_msg.states.push_back(state_msg);
        }

        intrinsics_pub_.publish(intrinsics_msg);
    }

    if (publish_data.publish_measurement_indices)
    {
        sensor_calib_msgs::MeasurementIndices msg;
        msg.header.stamp = now;
        msg.header.frame_id = reference_frame_id;

        for (const MeasurementIndexData& measurement_index : publish_data.measurement_indices)
        {
            sensor_calib_msgs::MeasurementIndex measurement_index_msg;
            measurement_index_msg.measurement_idx = measurement_index.measurement_idx;
            measurement_index_msg.measurement_id = measurement_index.measurement_id;
            msg.measurement_indices.push_back(measurement_index_msg);
        }
        if (!msg.measurement_indices.empty())
        {
            measurement_indices_pub_.publish(msg);
        }
    }

    visualization_msgs::MarkerArray marker_array;
    for (const VisualizationMarker& marker_data : publish_data.measurement_markers)
    {
        marker_array.markers.push_back(toRosMarker(marker_data, now));
    }
    for (const VisualizationMarker& marker_data : publish_data.expected_markers)
    {
        marker_array.markers.push_back(toRosMarker(marker_data, now));
    }
    if (!marker_array.markers.empty())
    {
        marker_pub_.publish(marker_array);
    }

    if (!publish_data.publish_debug_images)
    {
        return;
    }

    for (const DebugImageData& debug_image : publish_data.debug_images)
    {
        ros::Publisher& debug_image_publisher = debug_image_publishers_[debug_image.frame_id];
        if (!debug_image_publisher)
        {
            debug_image_publisher = nh_.advertise<sensor_msgs::Image>("debug_images/" + debug_image.frame_id, 1, true);
        }

        std_msgs::Header header;
        header.stamp = now;
        header.frame_id = debug_image.frame_id;
        debug_image_publisher.publish(cv_bridge::CvImage(header,
                                                         debug_image.image.channels() == 1 ?
                                                             sensor_msgs::image_encodings::MONO8 :
                                                             sensor_msgs::image_encodings::BGR8,
                                                         debug_image.image)
                                          .toImageMsg());
    }
}

void SensorCalibROS::publishStatusMsg(const std::string& status_msg) const noexcept
{
    std_msgs::String msg;
    msg.data = status_msg;
    status_pub_.publish(msg);
}

/// Init

void SensorCalibROS::reconfigure(extrinsic_sensor_calib::ExtrinsicSensorCalibConfig& config, uint32_t /*level*/)
{
    SensorCalibConfig core_config = core_.getConfig();
    core_config.max_measurement_age = config.max_measurement_age;
    core_config.use_optimized_sensor_pose_for_board_init = config.use_optimized_sensor_pose_for_board_init;
    core_config.set_all_board_poses_constant = config.set_all_board_poses_constant;
    core_config.set_all_sensor_poses_constant = config.set_all_sensor_poses_constant;
    core_config.max_solver_time = config.max_solver_time;
    core_config.show_camera_image_in_debug_image = config.show_camera_image_in_debug_image;
    core_config.show_error_lines = config.show_error_lines;
    core_config.show_pred_corner_points = config.show_pred_corner_points;
    core_config.show_measured_corner_points = config.show_measured_corner_points;
    core_config.show_all_measurements = config.show_all_measurements;
    core_.setConfig(core_config);
}

void SensorCalibROS::bindCoreCallbacks() noexcept
{
    core_.setLogger(sensorLogger());
    core_.pose_provider_ = [this](const FrameID& from_frame_id, const FrameID& to_frame_id)
    { return getPoseFromTF(from_frame_id, to_frame_id); };
    core_.status_reporter_ = [this](const std::string& status) { publishStatusMsg(status); };
}

FrameID SensorCalibROS::loadReferenceFrameId() const noexcept
{
    FrameID reference_frame_id;
    if (!nh_.getParam("reference_frame", reference_frame_id))
    {
        return "";
    }
    return reference_frame_id;
}

std::map<FrameID, std::unique_ptr<Sensor>> SensorCalibROS::loadSensorsFromConfig()
{
    std::map<FrameID, std::unique_ptr<Sensor>> sensors;
    detector_topics_.clear();
    for (const SensorType& sensor_loader : SensorRegistry::sensor_types)
    {
        XmlRpc::XmlRpcValue sensor_configs;
        if (!nh_.getParam(sensor_loader.sensor_config_field_name, sensor_configs))
        {
            log(LogLevel::Error,
                "Config",
                "Failed to get parameter '" + std::string(sensor_loader.sensor_config_field_name) + "'");
            continue;
        }

        if (sensor_configs.getType() != XmlRpc::XmlRpcValue::TypeArray)
        {
            log(LogLevel::Error,
                "Config",
                "Parameter '" + std::string(sensor_loader.sensor_config_field_name) +
                    "' has invalid type (expected array)");
            continue;
        }

        for (std::size_t i = 0; i < static_cast<std::size_t>(sensor_configs.size()); i++)
        {
            SensorConfigData sensor_config;
            std::optional<std::string> detector_topic;
            if (sensor_configs[static_cast<int>(i)].getType() != XmlRpc::XmlRpcValue::TypeStruct)
            {
                continue;
            }

            const XmlRpc::XmlRpcValue& sensor_config_xml = sensor_configs[static_cast<int>(i)];
            for (auto member_it = sensor_config_xml.begin(); member_it != sensor_config_xml.end(); ++member_it)
            {
                const std::string key = member_it->first;
                const XmlRpc::XmlRpcValue& value = member_it->second;

                if (key == "frame_id" && value.getType() == XmlRpc::XmlRpcValue::TypeString)
                {
                    sensor_config.frame_id = static_cast<std::string>(value);
                    continue;
                }
                if (key == "detector_topic" && value.getType() == XmlRpc::XmlRpcValue::TypeString)
                {
                    detector_topic = static_cast<std::string>(value);
                    continue;
                }
                if (value.getType() == XmlRpc::XmlRpcValue::TypeString)
                {
                    sensor_config.string_params.emplace(key, static_cast<std::string>(value));
                    continue;
                }
                if (value.getType() == XmlRpc::XmlRpcValue::TypeBoolean)
                {
                    sensor_config.bool_params.emplace(key, static_cast<bool>(value));
                    continue;
                }
                if (value.getType() == XmlRpc::XmlRpcValue::TypeInt ||
                    value.getType() == XmlRpc::XmlRpcValue::TypeDouble)
                {
                    sensor_config.numeric_params.emplace(key,
                                                         value.getType() == XmlRpc::XmlRpcValue::TypeDouble ?
                                                             static_cast<double>(value) :
                                                             static_cast<int>(value));
                }
            }

            if (!detector_topic)
            {
                log(LogLevel::Error,
                    "Config",
                    "Ignoring " + sensor_loader.sensor_name + " due to missing parameter 'detector_topic'");
                continue;
            }

            if (sensor_config.frame_id.empty())
            {
                log(LogLevel::Error,
                    "Config",
                    "Ignoring " + sensor_loader.sensor_name + " with missing parameter 'frame_id'");
                continue;
            }

            if (std::unique_ptr<Sensor> sensor =
                    SensorRegistry::createSensorFromConfig(sensor_loader, sensor_config, sensorLogger()))
            {
                detector_topics_[sensor->frame_id_] = *detector_topic;
                if (const Image2D* camera = dynamic_cast<const Image2D*>(sensor.get()))
                {
                    image_topics_[sensor->frame_id_] = sensor_config.string_params.count("image_topic")
                                                           ? sensor_config.string_params.at("image_topic")
                                                           : camera->cameraTopic() + "/image_color";
                }
                sensors.emplace(sensor->frame_id_, std::move(sensor));
            }
        }
    }
    return sensors;
}

std::map<BoardID, Board>
SensorCalibROS::loadBoardsFromParameters(const std::map<FrameID, std::unique_ptr<Sensor>>& sensors) const
{
    XmlRpc::XmlRpcValue board_config;
    if (!nh_.getParam("board_config/boards", board_config))
    {
        log(LogLevel::Fatal, "Config", "Failed to get parameter 'board_config/boards'");
        publishStatusMsg("Failed to get parameter 'board_config/boards'");
        ros::shutdown();
        std::exit(-1);
    }

    try
    {
        if (board_config.getType() != XmlRpc::XmlRpcValue::TypeArray)
        {
            log(LogLevel::Fatal, "Config", "Parameter 'board_config/boards' has invalid type (expected array)");
            publishStatusMsg("Parameter 'board_config/boards' has invalid type");
            ros::shutdown();
            std::exit(-1);
        }

        std::vector<BoardDescriptionData> board_descriptions;
        board_descriptions.reserve(board_config.size());

        for (std::size_t i = 0; i < static_cast<std::size_t>(board_config.size()); i++)
        {
            if (board_config[static_cast<int>(i)].getType() != XmlRpc::XmlRpcValue::TypeStruct)
            {
                continue;
            }

            const XmlRpc::XmlRpcValue& board_xml = board_config[static_cast<int>(i)];
            BoardDescriptionData board_description;
            if (board_xml.hasMember("name") && board_xml["name"].getType() == XmlRpc::XmlRpcValue::TypeString)
            {
                board_description.name = static_cast<std::string>(board_xml["name"]);
            }
            else
            {
                board_description.name = "board_" + std::to_string(i);
            }
            if (board_xml.hasMember("handheld") && board_xml["handheld"].getType() == XmlRpc::XmlRpcValue::TypeBoolean)
            {
                board_description.handheld = static_cast<bool>(board_xml["handheld"]);
            }

            for (auto member_it = board_xml.begin(); member_it != board_xml.end(); ++member_it)
            {
                const std::string member_name = member_it->first;
                const XmlRpc::XmlRpcValue& member_value = member_it->second;
                if (member_name == "name" || member_value.getType() != XmlRpc::XmlRpcValue::TypeArray)
                {
                    continue;
                }

                std::vector<BoardElementConfigData> elements;
                elements.reserve(member_value.size());
                for (std::size_t j = 0; j < static_cast<std::size_t>(member_value.size()); j++)
                {
                    if (member_value[static_cast<int>(j)].getType() != XmlRpc::XmlRpcValue::TypeStruct)
                    {
                        continue;
                    }

                    const XmlRpc::XmlRpcValue& element_xml = member_value[static_cast<int>(j)];
                    if (!element_xml.hasMember("id") || element_xml["id"].getType() != XmlRpc::XmlRpcValue::TypeInt)
                    {
                        continue;
                    }

                    BoardElementConfigData element;
                    element.id = std::to_string(static_cast<int>(element_xml["id"]));
                    for (auto field_it = element_xml.begin(); field_it != element_xml.end(); ++field_it)
                    {
                        const std::string field_name = field_it->first;
                        const XmlRpc::XmlRpcValue& field_value = field_it->second;
                        if (field_name == "id")
                        {
                            continue;
                        }
                        if (field_value.getType() != XmlRpc::XmlRpcValue::TypeInt &&
                            field_value.getType() != XmlRpc::XmlRpcValue::TypeDouble)
                        {
                            continue;
                        }

                        element.numeric_params.emplace(field_name,
                                                       field_value.getType() == XmlRpc::XmlRpcValue::TypeDouble ?
                                                           static_cast<double>(field_value) :
                                                           static_cast<int>(field_value));
                    }

                    elements.push_back(element);
                }

                board_description.members.emplace(member_name, elements);
            }

            board_descriptions.push_back(board_description);
        }

        return SensorCalib::buildBoardsFromDescriptions(board_descriptions, sensors, sensorLogger());
    }
    catch (const XmlRpc::XmlRpcException& e)
    {
        log(LogLevel::Fatal, "Config", "Error parsing board config: " + std::string(e.getMessage().c_str()));
        publishStatusMsg("Error parsing board config");
        ros::shutdown();
        std::exit(-1);
    }

    return {};
}

void SensorCalibROS::initPublishers() noexcept
{
    sensor_poses_pub_ = nh_.advertise<sensor_calib_msgs::EstimatedPoses>("sensor_poses", 10, true);
    board_poses_pub_ = nh_.advertise<sensor_calib_msgs::EstimatedPoses>("board_poses", 10, true);
    residuals_pub_ = nh_.advertise<sensor_calib_msgs::Residuals>("residuals", 10, true);
    overall_residuals_pub_ = nh_.advertise<sensor_calib_msgs::Residuals>("overall_residuals", 10, true);
    marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("debug_markers_array", 1, true);
    detection_status_pub_ = nh_.advertise<sensor_calib_msgs::DetectionStati>("detection_status", 10, true);
    measurement_indices_pub_ = nh_.advertise<sensor_calib_msgs::MeasurementIndices>("measurement_indices", 10, true);
    intrinsics_pub_ = nh_.advertise<sensor_calib_msgs::CameraIntrinsicsStates>("intrinsics", 10, true);
}

void SensorCalibROS::initSensorSubscriptions() noexcept
{
    sensor_subscribers_.clear();

    for (const auto& sensor_elem : core_.sensors_)
    {
        const FrameID& frame_id = sensor_elem.first;
        const Sensor& sensor = *sensor_elem.second;

        if (!detector_topics_.count(frame_id))
        {
            log(LogLevel::Warn,
                "Input",
                "No detector_topic configured for sensor '" + frame_id + "'. Skipping subscription.");
            continue;
        }

        createRos1SensorSubscription(
            nh_,
            core_,
            frame_id,
            detector_topics_[frame_id],
            sensor,
            [this]() { publishDetectionStatus(); },
            sensor_subscribers_);
    }

    updateCalibratedPreviewSubscriptions();
    publishDetectionStatus();
}

void SensorCalibROS::initRequestSubscriptions() noexcept
{
    request_subscribers_.push_back(
        nh_.subscribe<std_msgs::Bool>("requests/measure", 1, &SensorCalibROS::measureRequest, this));
    request_subscribers_.push_back(nh_.subscribe<std_msgs::Empty>(
        "requests/remove_last_measurement", 1, &SensorCalibROS::removeLastMeasurementRequest, this));
    request_subscribers_.push_back(
        nh_.subscribe<std_msgs::Empty>("requests/solve", 1, &SensorCalibROS::solveRequest, this));
    request_subscribers_.push_back(
        nh_.subscribe<std_msgs::Empty>("requests/verify", 1, &SensorCalibROS::verifyRequest, this));
    request_subscribers_.push_back(nh_.subscribe<sensor_calib_msgs::Reset>(
        "requests/reset_sensor_pose", 1, &SensorCalibROS::resetSensorPoseRequest, this));
    request_subscribers_.push_back(nh_.subscribe<sensor_calib_msgs::Reset>(
        "requests/reset_board_pose", 1, &SensorCalibROS::resetBoardPoseRequest, this));
    request_subscribers_.push_back(
        nh_.subscribe<std_msgs::Bool>("requests/preview", 1, &SensorCalibROS::previewRequest, this));
    request_subscribers_.push_back(
        nh_.subscribe<std_msgs::String>("requests/save_to_file", 1, &SensorCalibROS::saveToFileRequest, this));
    request_subscribers_.push_back(
        nh_.subscribe<std_msgs::String>("requests/load_from_file", 1, &SensorCalibROS::loadFromFileRequest, this));
    request_subscribers_.push_back(nh_.subscribe<sensor_calib_msgs::UseResiduals>(
        "requests/measurements_to_use", 1, &SensorCalibROS::updateUsedMeasurements, this));
    request_subscribers_.push_back(nh_.subscribe<sensor_calib_msgs::OptimizeSensorPoses>(
        "requests/sensor_poses_to_optimize", 1, &SensorCalibROS::updateOptimizedSensorPoses, this));
    request_subscribers_.push_back(nh_.subscribe<sensor_calib_msgs::OptimizeIntrinsicsArray>(
        "requests/intrinsics_to_optimize", 1, &SensorCalibROS::updateOptimizedIntrinsics, this));
    request_subscribers_.push_back(nh_.subscribe<sensor_calib_msgs::ResetIntrinsics>(
        "requests/reset_intrinsics", 1, &SensorCalibROS::resetIntrinsicsRequest, this));
    request_subscribers_.push_back(nh_.subscribe<std_msgs::Empty>(
        "requests/compute_uncertainties", 1, &SensorCalibROS::computeUncertaintiesRequest, this));
    request_subscribers_.push_back(nh_.subscribe<std_msgs::String>(
        "requests/write_camera_info_yaml", 1, &SensorCalibROS::writeCameraInfoYamlRequest, this));
    request_subscribers_.push_back(
        nh_.subscribe<std_msgs::Bool>("requests/auto_measure", 1, &SensorCalibROS::autoMeasureRequest, this));
    request_subscribers_.push_back(nh_.subscribe<sensor_calib_msgs::MeasurementIndex>(
        "requests/measurement_idx_to_visualize", 1, &SensorCalibROS::updateVisualizedMeasurement, this));
}

/// Outputs

void SensorCalibROS::publishDetectionStatus() const noexcept
{
    sensor_calib_msgs::DetectionStati detection_stati_msg;
    detection_stati_msg.header.stamp = ros::Time::now();

    for (const auto& sensor_elem : core_.sensors_)
    {
        const std::pair<double, std::size_t> detection_status = sensor_elem.second->currentDetectionStatus();
        const double stamp_sec = detection_status.first;
        const std::size_t num_detections = detection_status.second;
        sensor_calib_msgs::DetectionStatus detection_status_msg;
        detection_status_msg.header.frame_id = sensor_elem.first;
        detection_status_msg.header.stamp = ros::Time(stamp_sec);
        detection_status_msg.num_detections =
            static_cast<uint8_t>(std::min<std::size_t>(num_detections, std::numeric_limits<uint8_t>::max()));
        detection_stati_msg.detection_stati.push_back(detection_status_msg);
    }

    detection_status_pub_.publish(detection_stati_msg);
}

/// Helpers

Pose SensorCalibROS::getPoseFromTF(const std::string& from_frame_id, const std::string& to_frame_id) const noexcept
{
    for (int i = 0; i < tf_init_attempts_; i++)
    {
        geometry_msgs::TransformStamped transform_stamped;

        try
        {
            log(LogLevel::Info,
                "Initialization",
                "Getting transform from '" + from_frame_id + "' to '" + to_frame_id + "'...");

            transform_stamped =
                tf_buffer_.lookupTransform(from_frame_id, to_frame_id, ros::Time(0), ros::Duration(0.1));
        }
        catch (const std::exception&)
        {
            log(LogLevel::Warn,
                "Initialization",
                "No tf available for the initialization of frame '" + to_frame_id + "', trying again...");
            publishStatusMsg("No tf available for the initialization of frame '" + to_frame_id + "', trying again...");
            continue;
        }

        Pose result;
        result.translation.x() = transform_stamped.transform.translation.x;
        result.translation.y() = transform_stamped.transform.translation.y;
        result.translation.z() = transform_stamped.transform.translation.z;
        result.rotation.x() = transform_stamped.transform.rotation.x;
        result.rotation.y() = transform_stamped.transform.rotation.y;
        result.rotation.z() = transform_stamped.transform.rotation.z;
        result.rotation.w() = transform_stamped.transform.rotation.w;
        return result;
    }

    log(LogLevel::Warn,
        "Initialization",
        "No tf from '" + from_frame_id + "' to '" + to_frame_id + "', initializing with identity");
    publishStatusMsg("No tf from '" + from_frame_id + "' to '" + to_frame_id + "', initializing with identity");
    return Pose{};
}

visualization_msgs::Marker SensorCalibROS::toRosMarker(const VisualizationMarker& marker_data,
                                                       const ros::Time& stamp) const noexcept
{
    visualization_msgs::Marker marker;
    marker.header.frame_id = marker_data.frame_id;
    marker.header.stamp = stamp;
    marker.ns = marker_data.ns;
    marker.id = marker_data.id;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.pose.position.x = marker_data.position.x();
    marker.pose.position.y = marker_data.position.y();
    marker.pose.position.z = marker_data.position.z();
    marker.scale.x = marker_data.scale.x();
    marker.scale.y = marker_data.scale.y();
    marker.scale.z = marker_data.scale.z();
    marker.color.r = marker_data.color.red;
    marker.color.g = marker_data.color.green;
    marker.color.b = marker_data.color.blue;
    marker.color.a = marker_data.color.alpha;

    switch (marker_data.type)
    {
        case VisualizationMarkerType::Sphere:
            marker.type = visualization_msgs::Marker::SPHERE;
            break;
        case VisualizationMarkerType::Cube:
            marker.type = visualization_msgs::Marker::CUBE;
            break;
    }

    for (const Eigen::Vector3d& point : marker_data.points)
    {
        geometry_msgs::Point ros_point;
        ros_point.x = point.x();
        ros_point.y = point.y();
        ros_point.z = point.z();
        marker.points.push_back(ros_point);
    }

    return marker;
}

geometry_msgs::TransformStamped SensorCalibROS::toTransformStamped(const std::string& reference_frame_id,
                                                                   const EstimatedPoseData& estimated_pose,
                                                                   const ros::Time& stamp) const noexcept
{
    geometry_msgs::TransformStamped transform_stamped;
    transform_stamped.header.stamp = stamp;
    transform_stamped.header.frame_id = reference_frame_id;
    transform_stamped.child_frame_id = estimated_pose.child_frame_id;
    transform_stamped.transform.translation.x = estimated_pose.pose.translation.x();
    transform_stamped.transform.translation.y = estimated_pose.pose.translation.y();
    transform_stamped.transform.translation.z = estimated_pose.pose.translation.z();
    transform_stamped.transform.rotation.x = estimated_pose.pose.rotation.x();
    transform_stamped.transform.rotation.y = estimated_pose.pose.rotation.y();
    transform_stamped.transform.rotation.z = estimated_pose.pose.rotation.z();
    transform_stamped.transform.rotation.w = estimated_pose.pose.rotation.w();
    return transform_stamped;
}

sensor_calib_msgs::ResidualGroup
SensorCalibROS::toResidualGroup(const FramedResidualData& residual_group_data) const noexcept
{
    sensor_calib_msgs::ResidualGroup residual_group_msg;
    residual_group_msg.group = residual_group_data.frame_id;
    residual_group_msg.name = residual_group_data.residual.name;
    residual_group_msg.unit = residual_group_data.residual.unit;
    residual_group_msg.rmse =
        std::sqrt(residual_group_data.residual.residuals.array().square().mean()) * residual_group_data.residual.scale;
    residual_group_msg.count = residual_group_data.residual.residuals.size();
    residual_group_msg.min_residual =
        residual_group_data.residual.residuals.minCoeff() * residual_group_data.residual.scale;
    residual_group_msg.max_residual =
        residual_group_data.residual.residuals.maxCoeff() * residual_group_data.residual.scale;
    return residual_group_msg;
}

Logger SensorCalibROS::sensorLogger() const noexcept
{
    return [this](const LogMessage& message) { log(message.level, message.category, message.text); };
}

/// Logging

void SensorCalibROS::log(LogLevel level, std::string category, std::string text) const noexcept
{
    const std::string& message = text;
    const char* logger_name = category.c_str();

    switch (level)
    {
        case LogLevel::Debug:
            ROS_DEBUG_STREAM_NAMED(logger_name, message);
            return;
        case LogLevel::Info:
            ROS_INFO_STREAM_NAMED(logger_name, message);
            return;
        case LogLevel::Warn:
            ROS_WARN_STREAM_NAMED(logger_name, message);
            return;
        case LogLevel::Error:
            ROS_ERROR_STREAM_NAMED(logger_name, message);
            return;
        case LogLevel::Fatal:
            ROS_FATAL_STREAM_NAMED(logger_name, message);
            return;
    }
}
