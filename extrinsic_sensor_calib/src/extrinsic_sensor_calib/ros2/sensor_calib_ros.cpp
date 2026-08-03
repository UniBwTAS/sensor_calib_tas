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
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <type_traits>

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

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <visualization_msgs/msg/marker.hpp>
#include <Eigen/Geometry>

#include <sensor_calib_msgs/msg/pose_uncertainty.hpp>
#include <sensor_calib_msgs/msg/residual_group.hpp>

#include "../core/sensors/sensor_registry.h"
#include "sensor_subscription_registry.h"

#include "sensor_calib_ros.h"

SensorCalibROS2::SensorCalibROS2(const rclcpp::Node::SharedPtr& node) : node_(node), tf_buffer_(node_->get_clock())
{
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(tf_buffer_, node_, true);
    static_transform_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(node_);

    status_pub_ = node_->create_publisher<std_msgs::msg::String>("~/status", rclcpp::QoS(1).transient_local());

    std::string default_board_config_file;
    try
    {
        default_board_config_file =
            ament_index_cpp::get_package_share_directory("extrinsic_sensor_calib") + "/config/board_config.yaml";
    }
    catch (const std::exception&)
    {
        default_board_config_file.clear();
    }

    const std::string sensor_config_file = node_->declare_parameter<std::string>("sensor_config_file", "");
    const std::string board_config_file =
        node_->declare_parameter<std::string>("board_config_file", default_board_config_file);

    if (sensor_config_file.empty())
    {
        log(LogLevel::Fatal, "Config", "Missing parameter 'sensor_config_file'");
        publishStatusMsg("Missing parameter 'sensor_config_file'");
        rclcpp::shutdown();
        std::exit(-1);
    }
    if (board_config_file.empty())
    {
        log(LogLevel::Fatal, "Config", "Missing parameter 'board_config_file'");
        publishStatusMsg("Missing parameter 'board_config_file'");
        rclcpp::shutdown();
        std::exit(-1);
    }

    YAML::Node sensors_root;
    YAML::Node board_root;
    try
    {
        sensors_root = YAML::LoadFile(sensor_config_file);
    }
    catch (const std::exception& exception)
    {
        log(LogLevel::Fatal,
            "Config",
            "Failed to load sensor config file '" + sensor_config_file + "': " + exception.what());
        publishStatusMsg("Failed to load sensor config file");
        rclcpp::shutdown();
        std::exit(-1);
    }
    try
    {
        board_root = YAML::LoadFile(board_config_file);
    }
    catch (const std::exception& exception)
    {
        log(LogLevel::Fatal,
            "Config",
            "Failed to load board config file '" + board_config_file + "': " + exception.what());
        publishStatusMsg("Failed to load board config file");
        rclcpp::shutdown();
        std::exit(-1);
    }

    std::map<FrameID, std::unique_ptr<Sensor>> sensors = loadSensorsFromConfig(sensors_root);
    const FrameID reference_frame_id = loadReferenceFrameId(sensors_root);
    if (!reference_frame_id.empty() && sensors.find(reference_frame_id) == sensors.end())
    {
        log(LogLevel::Fatal,
            "Config",
            "Reference frame '" + reference_frame_id + "' is not part of the configured sensors");
        publishStatusMsg("Invalid sensor config");
        rclcpp::shutdown();
        std::exit(-1);
    }

    std::map<BoardID, Board> boards = loadBoardsFromConfig(board_root, sensors);

    core_ = SensorCalib(reference_frame_id, sensors, boards);
    bindCoreCallbacks();
    core_.setConfig(toCoreConfigFromNode());

    log(LogLevel::Info, "Config", "Loaded " + std::to_string(core_.boards_.size()) + " calibration targets");

    initPublishers();
    initSensorSubscriptions();
    initRequestSubscriptions();
    core_.initialize();

    parameter_callback_handle_ = node_->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) { return onSetParameters(parameters); });

    tf_init_attempts_ = static_cast<int>(node_->declare_parameter<int>("tf_init_attempts", 50));
    yaml_dir_ = node_->declare_parameter<std::string>("yaml_dir", "");

    const double auto_measure_interval =
        node_->declare_parameter<double>("automatic_measurements_interval", 1.0);
    auto_measure_timer_ = node_->create_wall_timer(std::chrono::duration<double>(auto_measure_interval),
                                                   [this]()
                                                   {
                                                       if (!auto_measure_active_)
                                                       {
                                                           return;
                                                       }
                                                       core_.handleAutoMeasureTick(node_->now().seconds());
                                                       publishResults();
                                                   });
}

/// Init

SensorCalibConfig SensorCalibROS2::toCoreConfigFromNode() const noexcept
{
    SensorCalibConfig core_config;

    const auto param_or_default = [this](const char* name, const auto default_value)
    {
        using T = std::decay_t<decltype(default_value)>;
        if (!node_->has_parameter(name))
        {
            return node_->declare_parameter<T>(name, default_value);
        }

        T value = default_value;
        node_->get_parameter_or<T>(name, value, default_value);
        return value;
    };

    core_config.max_measurement_age = param_or_default("max_measurement_age", core_config.max_measurement_age);
    core_config.use_optimized_sensor_pose_for_board_init = param_or_default(
        "use_optimized_sensor_pose_for_board_init", core_config.use_optimized_sensor_pose_for_board_init);
    core_config.set_all_board_poses_constant =
        param_or_default("set_all_board_poses_constant", core_config.set_all_board_poses_constant);
    core_config.set_all_sensor_poses_constant =
        param_or_default("set_all_sensor_poses_constant", core_config.set_all_sensor_poses_constant);
    core_config.max_solver_time = param_or_default("max_solver_time", core_config.max_solver_time);
    core_config.show_camera_image_in_debug_image =
        param_or_default("show_camera_image_in_debug_image", core_config.show_camera_image_in_debug_image);
    core_config.show_error_lines = param_or_default("show_error_lines", core_config.show_error_lines);
    core_config.show_pred_corner_points =
        param_or_default("show_pred_corner_points", core_config.show_pred_corner_points);
    core_config.show_measured_corner_points =
        param_or_default("show_measured_corner_points", core_config.show_measured_corner_points);
    core_config.show_all_measurements = param_or_default("show_all_measurements", core_config.show_all_measurements);
    return core_config;
}

rcl_interfaces::msg::SetParametersResult
SensorCalibROS2::onSetParameters(const std::vector<rclcpp::Parameter>& parameters) noexcept
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    SensorCalibConfig config = core_.getConfig();
    for (const rclcpp::Parameter& parameter : parameters)
    {
        try
        {
            const std::string& name = parameter.get_name();
            if (name == "max_measurement_age")
            {
                config.max_measurement_age = parameter.as_double();
            }
            else if (name == "use_optimized_sensor_pose_for_board_init")
            {
                config.use_optimized_sensor_pose_for_board_init = parameter.as_bool();
            }
            else if (name == "set_all_board_poses_constant")
            {
                config.set_all_board_poses_constant = parameter.as_bool();
            }
            else if (name == "set_all_sensor_poses_constant")
            {
                config.set_all_sensor_poses_constant = parameter.as_bool();
            }
            else if (name == "max_solver_time")
            {
                config.max_solver_time = parameter.as_double();
            }
            else if (name == "show_camera_image_in_debug_image")
            {
                config.show_camera_image_in_debug_image = parameter.as_bool();
            }
            else if (name == "show_error_lines")
            {
                config.show_error_lines = parameter.as_bool();
            }
            else if (name == "show_pred_corner_points")
            {
                config.show_pred_corner_points = parameter.as_bool();
            }
            else if (name == "show_measured_corner_points")
            {
                config.show_measured_corner_points = parameter.as_bool();
            }
            else if (name == "show_all_measurements")
            {
                config.show_all_measurements = parameter.as_bool();
            }
        }
        catch (const rclcpp::ParameterTypeException& exception)
        {
            result.successful = false;
            result.reason = exception.what();
            return result;
        }
    }

    core_.setConfig(config);
    return result;
}

FrameID SensorCalibROS2::loadReferenceFrameId(const YAML::Node& sensors_root) const noexcept
{
    const std::string configured_reference_frame = node_->declare_parameter<std::string>("reference_frame", "");
    if (!configured_reference_frame.empty())
    {
        return configured_reference_frame;
    }

    if (sensors_root && sensors_root["reference_frame"] && sensors_root["reference_frame"].IsScalar())
    {
        return sensors_root["reference_frame"].as<std::string>();
    }

    return "";
}

std::map<FrameID, std::unique_ptr<Sensor>> SensorCalibROS2::loadSensorsFromConfig(const YAML::Node& sensors_root)
{
    std::map<FrameID, std::unique_ptr<Sensor>> sensors;
    detector_topics_.clear();

    for (const SensorType& sensor_loader : SensorRegistry::sensor_types)
    {
        if (!sensors_root[sensor_loader.sensor_config_field_name] ||
            !sensors_root[sensor_loader.sensor_config_field_name].IsSequence())
        {
            log(LogLevel::Warn,
                "Config",
                "Missing or invalid sensor list '" + std::string(sensor_loader.sensor_config_field_name) + "'");
            continue;
        }

        const YAML::Node sensor_configs_yaml = sensors_root[sensor_loader.sensor_config_field_name];
        for (const auto& sensor_config_yaml : sensor_configs_yaml)
        {
            SensorConfigData sensor_config;
            std::optional<std::string> detector_topic;
            if (!sensor_config_yaml || !sensor_config_yaml.IsMap())
            {
                continue;
            }

            for (const auto& entry : sensor_config_yaml)
            {
                if (!entry.first.IsScalar() || !entry.second.IsScalar())
                {
                    continue;
                }

                const std::string key = entry.first.as<std::string>();
                const std::string value = entry.second.as<std::string>();

                if (key == "frame_id")
                {
                    sensor_config.frame_id = value;
                    continue;
                }
                if (key == "detector_topic")
                {
                    detector_topic = value;
                    continue;
                }

                std::string normalized = value;
                std::transform(normalized.begin(),
                               normalized.end(),
                               normalized.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                if (normalized == "true" || normalized == "false")
                {
                    sensor_config.bool_params.emplace(key, normalized == "true");
                    continue;
                }

                char* end = nullptr;
                const double numeric_value = std::strtod(value.c_str(), &end);
                if (end != nullptr && *end == '\0')
                {
                    sensor_config.numeric_params.emplace(key, numeric_value);
                    continue;
                }

                sensor_config.string_params.emplace(key, value);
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
SensorCalibROS2::loadBoardsFromConfig(const YAML::Node& board_root,
                                      const std::map<FrameID, std::unique_ptr<Sensor>>& sensors) const
{
    if (!board_root["boards"] || !board_root["boards"].IsSequence())
    {
        log(LogLevel::Fatal, "Config", "Missing or invalid key 'boards' in board config file");
        publishStatusMsg("Invalid board config file");
        rclcpp::shutdown();
        std::exit(-1);
    }

    std::vector<BoardDescriptionData> board_descriptions;
    board_descriptions.reserve(board_root["boards"].size());
    for (std::size_t i = 0; i < board_root["boards"].size(); i++)
    {
        const YAML::Node board_yaml = board_root["boards"][i];
        if (!board_yaml.IsMap())
        {
            continue;
        }

        BoardDescriptionData board_description;
        if (board_yaml["name"] && board_yaml["name"].IsScalar())
        {
            board_description.name = board_yaml["name"].as<std::string>();
        }
        else
        {
            board_description.name = "board_" + std::to_string(i);
        }
        if (board_yaml["handheld"] && board_yaml["handheld"].IsScalar())
        {
            board_description.handheld = board_yaml["handheld"].as<bool>(false);
        }

        for (const auto& member_entry : board_yaml)
        {
            if (!member_entry.first.IsScalar())
            {
                continue;
            }
            const std::string member_name = member_entry.first.as<std::string>();
            const YAML::Node member_value = member_entry.second;
            if (member_name == "name" || !member_value.IsSequence())
            {
                continue;
            }

            std::vector<BoardElementConfigData> elements;
            elements.reserve(member_value.size());
            for (const auto& element_yaml : member_value)
            {
                if (!element_yaml.IsMap() || !element_yaml["id"] || !element_yaml["id"].IsScalar())
                {
                    continue;
                }

                BoardElementConfigData element;
                element.id = element_yaml["id"].as<std::string>();
                for (const auto& field_entry : element_yaml)
                {
                    if (!field_entry.first.IsScalar() || !field_entry.second.IsScalar())
                    {
                        continue;
                    }
                    const std::string field_name = field_entry.first.as<std::string>();
                    if (field_name == "id")
                    {
                        continue;
                    }

                    const std::string field_value = field_entry.second.as<std::string>();
                    char* end = nullptr;
                    const double numeric_value = std::strtod(field_value.c_str(), &end);
                    if (end == nullptr || *end != '\0')
                    {
                        continue;
                    }

                    element.numeric_params.emplace(field_name, numeric_value);
                }

                elements.push_back(element);
            }

            board_description.members.emplace(member_name, elements);
        }

        board_descriptions.push_back(board_description);
    }

    return SensorCalib::buildBoardsFromDescriptions(board_descriptions, sensors, sensorLogger());
}

void SensorCalibROS2::bindCoreCallbacks() noexcept
{
    core_.setLogger(sensorLogger());
    core_.pose_provider_ = [this](const FrameID& from_frame_id, const FrameID& to_frame_id)
    { return getPoseFromTF(from_frame_id, to_frame_id); };
    core_.status_reporter_ = [this](const std::string& status) { publishStatusMsg(status); };
}

void SensorCalibROS2::initPublishers() noexcept
{
    const rclcpp::QoS latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    sensor_poses_pub_ = node_->create_publisher<sensor_calib_msgs::msg::EstimatedPoses>("~/sensor_poses", latched_qos);
    board_poses_pub_ = node_->create_publisher<sensor_calib_msgs::msg::EstimatedPoses>("~/board_poses", latched_qos);
    residuals_pub_ = node_->create_publisher<sensor_calib_msgs::msg::Residuals>("~/residuals", latched_qos);
    overall_residuals_pub_ =
        node_->create_publisher<sensor_calib_msgs::msg::Residuals>("~/overall_residuals", latched_qos);
    marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("~/debug_markers_array", latched_qos);
    detection_status_pub_ =
        node_->create_publisher<sensor_calib_msgs::msg::DetectionStati>("~/detection_status", latched_qos);
    measurement_indices_pub_ =
        node_->create_publisher<sensor_calib_msgs::msg::MeasurementIndices>("~/measurement_indices", latched_qos);
    intrinsics_pub_ = node_->create_publisher<sensor_calib_msgs::msg::CameraIntrinsicsStates>("~/intrinsics", latched_qos);
}

void SensorCalibROS2::initSensorSubscriptions() noexcept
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

        createRos2SensorSubscription(
            node_,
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

void SensorCalibROS2::initRequestSubscriptions() noexcept
{
    request_subscribers_.push_back(node_->create_subscription<std_msgs::msg::Bool>(
        "~/requests/measure", 1, [this](const std_msgs::msg::Bool::ConstSharedPtr msg) { measureRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<std_msgs::msg::Empty>(
        "~/requests/remove_last_measurement",
        1,
        [this](const std_msgs::msg::Empty::ConstSharedPtr msg) { removeLastMeasurementRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<std_msgs::msg::Empty>(
        "~/requests/solve", 1, [this](const std_msgs::msg::Empty::ConstSharedPtr msg) { solveRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<std_msgs::msg::Empty>(
        "~/requests/verify", 1, [this](const std_msgs::msg::Empty::ConstSharedPtr msg) { verifyRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<sensor_calib_msgs::msg::Reset>(
        "~/requests/reset_sensor_pose",
        1,
        [this](const sensor_calib_msgs::msg::Reset::ConstSharedPtr msg) { resetSensorPoseRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<sensor_calib_msgs::msg::Reset>(
        "~/requests/reset_board_pose",
        1,
        [this](const sensor_calib_msgs::msg::Reset::ConstSharedPtr msg) { resetBoardPoseRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<std_msgs::msg::Bool>(
        "~/requests/preview", 1, [this](const std_msgs::msg::Bool::ConstSharedPtr msg) { previewRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<std_msgs::msg::String>(
        "~/requests/save_to_file",
        1,
        [this](const std_msgs::msg::String::ConstSharedPtr msg) { saveToFileRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<std_msgs::msg::String>(
        "~/requests/load_from_file",
        1,
        [this](const std_msgs::msg::String::ConstSharedPtr msg) { loadFromFileRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<sensor_calib_msgs::msg::UseResiduals>(
        "~/requests/measurements_to_use",
        1,
        [this](const sensor_calib_msgs::msg::UseResiduals::ConstSharedPtr msg) { updateUsedMeasurements(msg); }));
    request_subscribers_.push_back(node_->create_subscription<sensor_calib_msgs::msg::OptimizeIntrinsicsArray>(
        "~/requests/intrinsics_to_optimize",
        1,
        [this](const sensor_calib_msgs::msg::OptimizeIntrinsicsArray::ConstSharedPtr msg)
        { updateOptimizedIntrinsics(msg); }));
    request_subscribers_.push_back(node_->create_subscription<sensor_calib_msgs::msg::ResetIntrinsics>(
        "~/requests/reset_intrinsics",
        1,
        [this](const sensor_calib_msgs::msg::ResetIntrinsics::ConstSharedPtr msg) { resetIntrinsicsRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<std_msgs::msg::Empty>(
        "~/requests/compute_uncertainties",
        1,
        [this](const std_msgs::msg::Empty::ConstSharedPtr msg) { computeUncertaintiesRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<std_msgs::msg::String>(
        "~/requests/write_camera_info_yaml",
        1,
        [this](const std_msgs::msg::String::ConstSharedPtr msg) { writeCameraInfoYamlRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<std_msgs::msg::Bool>(
        "~/requests/auto_measure",
        1,
        [this](const std_msgs::msg::Bool::ConstSharedPtr msg) { autoMeasureRequest(msg); }));
    request_subscribers_.push_back(node_->create_subscription<sensor_calib_msgs::msg::OptimizeSensorPoses>(
        "~/requests/sensor_poses_to_optimize",
        1,
        [this](const sensor_calib_msgs::msg::OptimizeSensorPoses::ConstSharedPtr msg)
        { updateOptimizedSensorPoses(msg); }));
    request_subscribers_.push_back(node_->create_subscription<sensor_calib_msgs::msg::MeasurementIndex>(
        "~/requests/measurement_idx_to_visualize",
        1,
        [this](const sensor_calib_msgs::msg::MeasurementIndex::ConstSharedPtr msg)
        { updateVisualizedMeasurement(msg); }));
}

/// Inputs

void SensorCalibROS2::measureRequest(const std_msgs::msg::Bool::ConstSharedPtr& new_board_pose) noexcept
{
    core_.handleMeasureRequest(new_board_pose->data, node_->now().seconds());
}

void SensorCalibROS2::removeLastMeasurementRequest(const std_msgs::msg::Empty::ConstSharedPtr&) noexcept
{
    core_.handleRemoveLastMeasurementRequest();
}

void SensorCalibROS2::solveRequest(const std_msgs::msg::Empty::ConstSharedPtr&) noexcept
{
    core_.handleSolveRequest();
}

void SensorCalibROS2::verifyRequest(const std_msgs::msg::Empty::ConstSharedPtr&) noexcept
{
    core_.handleVerifyRequest();
}

void SensorCalibROS2::resetSensorPoseRequest(const sensor_calib_msgs::msg::Reset::ConstSharedPtr& msg) noexcept
{
    PoseResetMode mode = PoseResetMode::Initial;
    if (msg->mode == sensor_calib_msgs::msg::Reset::MODE_ZERO)
    {
        mode = PoseResetMode::Zero;
    }
    else if (msg->mode == sensor_calib_msgs::msg::Reset::MODE_CURRENT_TF)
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

void SensorCalibROS2::resetBoardPoseRequest(const sensor_calib_msgs::msg::Reset::ConstSharedPtr& msg) noexcept
{
    core_.handleBoardPoseResetRequest(msg->from_frame_id, msg->to_frame_id);
}

void SensorCalibROS2::previewRequest(const std_msgs::msg::Bool::ConstSharedPtr& msg) noexcept
{
    core_.handlePreviewRequest(msg->data);
    preview_active_ = msg->data;
    updateCalibratedPreviewSubscriptions();
}

void SensorCalibROS2::updateCalibratedPreviewSubscriptions() noexcept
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
            node_, core_, sensor_elem.first, image_topics_[sensor_elem.first], preview_image_subscribers_);
    }
}

void SensorCalibROS2::updateUsedMeasurements(const sensor_calib_msgs::msg::UseResiduals::ConstSharedPtr& msg) noexcept
{
    for (const sensor_calib_msgs::msg::UseResidual& residual : msg->use_residuals)
    {
        core_.handleMeasurementUsageRequest(residual.group, residual.name, residual.use);
    }
}

void SensorCalibROS2::updateOptimizedSensorPoses(
    const sensor_calib_msgs::msg::OptimizeSensorPoses::ConstSharedPtr& msg) noexcept
{
    for (const sensor_calib_msgs::msg::OptimizeSensorPose& pose_config : msg->optimize_sensor_poses)
    {
        core_.handleOptimizeSensorPoseRequest(pose_config.from_frame,
                                              pose_config.to_frame,
                                              pose_config.optimize_translation_x,
                                              pose_config.optimize_translation_y,
                                              pose_config.optimize_translation_z,
                                              pose_config.optimize_rotation);
    }
}

void SensorCalibROS2::updateOptimizedIntrinsics(
    const sensor_calib_msgs::msg::OptimizeIntrinsicsArray::ConstSharedPtr& msg) noexcept
{
    for (const sensor_calib_msgs::msg::OptimizeIntrinsics& camera : msg->cameras)
    {
        core_.handleOptimizeIntrinsicsRequest(
            camera.frame_id, camera.camera_model, camera.optimize_k, camera.optimize_d);
    }
}

void SensorCalibROS2::resetIntrinsicsRequest(const sensor_calib_msgs::msg::ResetIntrinsics::ConstSharedPtr& msg) noexcept
{
    core_.handleResetIntrinsicsRequest(msg->frame_id,
                                       msg->mode == sensor_calib_msgs::msg::ResetIntrinsics::MODE_CAMERA_INFO
                                           ? IntrinsicsResetMode::CameraInfo
                                           : IntrinsicsResetMode::Trivial);
}

void SensorCalibROS2::computeUncertaintiesRequest(const std_msgs::msg::Empty::ConstSharedPtr&) noexcept
{
    core_.handleComputeUncertaintiesRequest();
    publishResults();
}

void SensorCalibROS2::writeCameraInfoYamlRequest(const std_msgs::msg::String::ConstSharedPtr& msg) noexcept
{
    core_.writeCameraInfoYaml(msg->data.empty() ? yaml_dir_ : msg->data);
}

void SensorCalibROS2::autoMeasureRequest(const std_msgs::msg::Bool::ConstSharedPtr& msg) noexcept
{
    auto_measure_active_ = msg->data;
    core_.intrinsics_changed_ = true;
    log(LogLevel::Info,
        "Measurement",
        auto_measure_active_ ? "Intrinsics auto-capture started" : "Intrinsics auto-capture stopped");
    core_.publishStatus(auto_measure_active_ ? "Intrinsics auto-capture started" : "Idle");
}

void SensorCalibROS2::updateVisualizedMeasurement(
    const sensor_calib_msgs::msg::MeasurementIndex::ConstSharedPtr& msg) noexcept
{
    core_.handleVisualizedMeasurementRequest(msg->measurement_idx, msg->measurement_id);
}

void SensorCalibROS2::saveToFileRequest(const std_msgs::msg::String::ConstSharedPtr& msg) noexcept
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

void SensorCalibROS2::loadFromFileRequest(const std_msgs::msg::String::ConstSharedPtr& msg) noexcept
{
    core_.publishStatus("Loading '" + msg->data + "'...");
    if (core_.loadFromFile(msg->data))
    {
        initSensorSubscriptions();
    }
}

/// Outputs

void SensorCalibROS2::publishDetectionStatus() const noexcept
{
    sensor_calib_msgs::msg::DetectionStati detection_stati_msg;
    detection_stati_msg.header.stamp = node_->now();

    for (const auto& sensor_elem : core_.sensors_)
    {
        const std::pair<double, std::size_t> detection_status = sensor_elem.second->currentDetectionStatus();
        const double stamp_sec = detection_status.first;
        const std::size_t num_detections = detection_status.second;
        sensor_calib_msgs::msg::DetectionStatus detection_status_msg;
        detection_status_msg.header.frame_id = sensor_elem.first;
        detection_status_msg.header.stamp =
            rclcpp::Time(static_cast<int64_t>(std::llround(std::max(0.0, stamp_sec) * 1e9)));
        detection_status_msg.num_detections =
            static_cast<uint8_t>(std::min<std::size_t>(num_detections, std::numeric_limits<uint8_t>::max()));
        detection_stati_msg.detection_stati.push_back(detection_status_msg);
    }

    detection_status_pub_->publish(detection_stati_msg);
}

void SensorCalibROS2::publishResults() noexcept
{
    const rclcpp::Time now = node_->now();
    // A backward sim-time jump (looping bag) makes rviz wipe its displays; re-send the cached results.
    if (now < last_publish_time_)
        core_.republishResults();
    last_publish_time_ = now;

    const SensorCalibPublishData publish_data = core_.publishResults();
    const std::string& reference_frame_id = publish_data.reference_frame_id;

    publishStatusMsg(publish_data.status_msg);

    if (publish_data.publish_residuals)
    {
        sensor_calib_msgs::msg::Residuals current_residuals_msg;
        sensor_calib_msgs::msg::Residuals overall_residuals_msg;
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

        residuals_pub_->publish(current_residuals_msg);
        overall_residuals_pub_->publish(overall_residuals_msg);
    }

    if (publish_data.publish_sensor_poses)
    {
        sensor_calib_msgs::msg::EstimatedPoses sensor_poses_msg;

        for (const EstimatedPoseData& tf_sensor_pose : publish_data.tf_sensor_poses)
        {
            geometry_msgs::msg::TransformStamped transform_stamped =
                toTransformStamped(reference_frame_id, tf_sensor_pose, now);
            static_transform_broadcaster_->sendTransform(transform_stamped);
        }

        for (const EstimatedPoseData& estimated_pose : publish_data.sensor_estimated_poses)
        {
            sensor_poses_msg.poses.push_back(toTransformStamped(reference_frame_id, estimated_pose, now));

            EstimatedPoseData pose_in_vehicle_coordinates = estimated_pose;
            pose_in_vehicle_coordinates.pose = estimated_pose.pose_in_vehicle_coordinate_system;
            sensor_poses_msg.poses_in_vehicle_coordinate_system.push_back(
                toTransformStamped(reference_frame_id, pose_in_vehicle_coordinates, now));

            sensor_calib_msgs::msg::PoseUncertainty uncertainty_msg;
            uncertainty_msg.child_frame_id = estimated_pose.child_frame_id;
            for (std::size_t i = 0; i < 6; i++)
            {
                uncertainty_msg.sigma[i] = estimated_pose.sigma[i];
            }
            sensor_poses_msg.uncertainties.push_back(uncertainty_msg);
        }

        sensor_poses_pub_->publish(sensor_poses_msg);
    }

    if (publish_data.publish_board_poses)
    {
        sensor_calib_msgs::msg::EstimatedPoses board_poses_msg;

        for (const EstimatedPoseData& estimated_pose : publish_data.board_estimated_poses)
        {
            board_poses_msg.poses.push_back(toTransformStamped(reference_frame_id, estimated_pose, now));
        }

        for (const geometry_msgs::msg::TransformStamped& board_pose : board_poses_msg.poses)
        {
            static_transform_broadcaster_->sendTransform(board_pose);
        }

        board_poses_pub_->publish(board_poses_msg);
    }

    if (publish_data.publish_intrinsics)
    {
        sensor_calib_msgs::msg::CameraIntrinsicsStates intrinsics_msg;
        intrinsics_msg.header.stamp = now;
        intrinsics_msg.header.frame_id = reference_frame_id;
        intrinsics_msg.auto_measure_active = auto_measure_active_;

        for (const CameraIntrinsicsStateData& state : publish_data.intrinsics_states)
        {
            sensor_calib_msgs::msg::CameraIntrinsicsState state_msg;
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

        intrinsics_pub_->publish(intrinsics_msg);
    }

    if (publish_data.publish_measurement_indices)
    {
        sensor_calib_msgs::msg::MeasurementIndices msg;
        msg.header.stamp = now;
        msg.header.frame_id = reference_frame_id;

        for (const MeasurementIndexData& measurement_index : publish_data.measurement_indices)
        {
            sensor_calib_msgs::msg::MeasurementIndex measurement_index_msg;
            measurement_index_msg.measurement_idx = measurement_index.measurement_idx;
            measurement_index_msg.measurement_id = measurement_index.measurement_id;
            msg.measurement_indices.push_back(measurement_index_msg);
        }
        if (!msg.measurement_indices.empty())
        {
            measurement_indices_pub_->publish(msg);
        }
    }

    visualization_msgs::msg::MarkerArray marker_array;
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
        marker_pub_->publish(marker_array);
    }

    if (publish_data.publish_debug_images)
    {
        for (const DebugImageData& debug_image : publish_data.debug_images)
        {
            rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr& debug_image_publisher =
                debug_image_publishers_[debug_image.frame_id];
            if (!debug_image_publisher)
            {
                debug_image_publisher = node_->create_publisher<sensor_msgs::msg::Image>(
                    "~/debug_images/" + debug_image.frame_id, rclcpp::SensorDataQoS().keep_last(1));
            }

            std_msgs::msg::Header header;
            header.stamp = now;
            header.frame_id = debug_image.frame_id;
            const sensor_msgs::msg::Image::SharedPtr image_msg =
                cv_bridge::CvImage(header,
                                   debug_image.image.channels() == 1 ? sensor_msgs::image_encodings::MONO8 :
                                                                       sensor_msgs::image_encodings::BGR8,
                                   debug_image.image)
                    .toImageMsg();
            cached_debug_images_[debug_image.frame_id] = image_msg;
            debug_image_publisher->publish(*image_msg);
        }
    }
    else
    {
        for (const auto& cached_elem : cached_debug_images_)
        {
            const auto publisher_elem = debug_image_publishers_.find(cached_elem.first);
            if (publisher_elem != debug_image_publishers_.end())
            {
                publisher_elem->second->publish(*cached_elem.second);
            }
        }
    }
}

void SensorCalibROS2::publishStatusMsg(const std::string& status_msg) const noexcept
{
    std_msgs::msg::String msg;
    msg.data = status_msg;
    status_pub_->publish(msg);
}

/// Helpers

Pose SensorCalibROS2::getPoseFromTF(const std::string& from_frame_id, const std::string& to_frame_id) const noexcept
{
    for (int i = 0; i < tf_init_attempts_ && rclcpp::ok(); i++)
    {
        try
        {
            log(LogLevel::Info,
                "Initialization",
                "Getting transform from '" + from_frame_id + "' to '" + to_frame_id + "'...");

            const geometry_msgs::msg::TransformStamped transform_stamped =
                tf_buffer_.lookupTransform(from_frame_id, to_frame_id, tf2::TimePointZero, tf2::durationFromSec(0.1));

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
        catch (const tf2::TransformException&)
        {
            log(LogLevel::Warn,
                "Initialization",
                "No tf available for the initialization of frame '" + to_frame_id + "', trying again...");
            publishStatusMsg("No tf available for the initialization of frame '" + to_frame_id + "', trying again...");
        }
    }

    log(LogLevel::Warn,
        "Initialization",
        "No tf from '" + from_frame_id + "' to '" + to_frame_id + "', initializing with identity");
    publishStatusMsg("No tf from '" + from_frame_id + "' to '" + to_frame_id + "', initializing with identity");
    return Pose{};
}

visualization_msgs::msg::Marker SensorCalibROS2::toRosMarker(const VisualizationMarker& marker_data,
                                                             const rclcpp::Time& stamp) const noexcept
{
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = marker_data.frame_id;
    marker.header.stamp = stamp;
    marker.ns = marker_data.ns;
    marker.id = marker_data.id;
    marker.action = visualization_msgs::msg::Marker::ADD;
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
            marker.type = visualization_msgs::msg::Marker::SPHERE;
            break;
        case VisualizationMarkerType::Cube:
            marker.type = visualization_msgs::msg::Marker::CUBE;
            break;
    }

    for (const Eigen::Vector3d& point : marker_data.points)
    {
        geometry_msgs::msg::Point ros_point;
        ros_point.x = point.x();
        ros_point.y = point.y();
        ros_point.z = point.z();
        marker.points.push_back(ros_point);
    }

    return marker;
}

geometry_msgs::msg::TransformStamped SensorCalibROS2::toTransformStamped(const std::string& reference_frame_id,
                                                                         const EstimatedPoseData& estimated_pose,
                                                                         const rclcpp::Time& stamp) const noexcept
{
    geometry_msgs::msg::TransformStamped transform_stamped;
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

sensor_calib_msgs::msg::ResidualGroup
SensorCalibROS2::toResidualGroup(const FramedResidualData& residual_group_data) const noexcept
{
    sensor_calib_msgs::msg::ResidualGroup residual_group_msg;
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

Logger SensorCalibROS2::sensorLogger() const noexcept
{
    return [this](const LogMessage& message) { log(message.level, message.category, message.text); };
}

/// Logging

void SensorCalibROS2::log(LogLevel level, std::string category, std::string text) const noexcept
{
    const std::string message = "[" + category + "] " + text;

    switch (level)
    {
        case LogLevel::Debug:
            RCLCPP_DEBUG_STREAM(node_->get_logger(), message);
            return;
        case LogLevel::Info:
            RCLCPP_INFO_STREAM(node_->get_logger(), message);
            return;
        case LogLevel::Warn:
            RCLCPP_WARN_STREAM(node_->get_logger(), message);
            return;
        case LogLevel::Error:
            RCLCPP_ERROR_STREAM(node_->get_logger(), message);
            return;
        case LogLevel::Fatal:
            RCLCPP_FATAL_STREAM(node_->get_logger(), message);
            return;
    }
}
