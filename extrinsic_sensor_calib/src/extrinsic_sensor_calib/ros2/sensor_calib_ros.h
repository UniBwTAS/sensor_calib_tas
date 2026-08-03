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

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <yaml-cpp/yaml.h>

#include <sensor_calib_msgs/msg/camera_intrinsics_states.hpp>
#include <sensor_calib_msgs/msg/detection_stati.hpp>
#include <sensor_calib_msgs/msg/estimated_poses.hpp>
#include <sensor_calib_msgs/msg/measurement_index.hpp>
#include <sensor_calib_msgs/msg/measurement_indices.hpp>
#include <sensor_calib_msgs/msg/optimize_intrinsics_array.hpp>
#include <sensor_calib_msgs/msg/optimize_sensor_poses.hpp>
#include <sensor_calib_msgs/msg/reset.hpp>
#include <sensor_calib_msgs/msg/reset_intrinsics.hpp>
#include <sensor_calib_msgs/msg/residual_group.hpp>
#include <sensor_calib_msgs/msg/residuals.hpp>
#include <sensor_calib_msgs/msg/use_residuals.hpp>

#include "../core/sensor_calib.h"

class SensorCalibROS2
{
  public:
    SensorCalibROS2(const rclcpp::Node::SharedPtr& node);

    /// Inputs
    void measureRequest(const std_msgs::msg::Bool::ConstSharedPtr& new_board_pose) noexcept;
    void removeLastMeasurementRequest(const std_msgs::msg::Empty::ConstSharedPtr&) noexcept;
    void solveRequest(const std_msgs::msg::Empty::ConstSharedPtr&) noexcept;
    void verifyRequest(const std_msgs::msg::Empty::ConstSharedPtr&) noexcept;
    void resetSensorPoseRequest(const sensor_calib_msgs::msg::Reset::ConstSharedPtr&) noexcept;
    void resetBoardPoseRequest(const sensor_calib_msgs::msg::Reset::ConstSharedPtr&) noexcept;
    void previewRequest(const std_msgs::msg::Bool::ConstSharedPtr&) noexcept;
    bool preview_active_{false};
    void updateUsedMeasurements(const sensor_calib_msgs::msg::UseResiduals::ConstSharedPtr&) noexcept;
    void updateOptimizedSensorPoses(const sensor_calib_msgs::msg::OptimizeSensorPoses::ConstSharedPtr&) noexcept;
    void updateOptimizedIntrinsics(const sensor_calib_msgs::msg::OptimizeIntrinsicsArray::ConstSharedPtr&) noexcept;
    void resetIntrinsicsRequest(const sensor_calib_msgs::msg::ResetIntrinsics::ConstSharedPtr&) noexcept;
    void computeUncertaintiesRequest(const std_msgs::msg::Empty::ConstSharedPtr&) noexcept;
    void writeCameraInfoYamlRequest(const std_msgs::msg::String::ConstSharedPtr& msg) noexcept;
    void autoMeasureRequest(const std_msgs::msg::Bool::ConstSharedPtr& msg) noexcept;
    void updateVisualizedMeasurement(const sensor_calib_msgs::msg::MeasurementIndex::ConstSharedPtr&) noexcept;
    void saveToFileRequest(const std_msgs::msg::String::ConstSharedPtr& msg) noexcept;
    void loadFromFileRequest(const std_msgs::msg::String::ConstSharedPtr& msg) noexcept;

    /// Outputs
    void publishResults() noexcept;
    void publishStatusMsg(const std::string& status_msg = "Idle") const noexcept;

  private:
    /// Init
    SensorCalibConfig toCoreConfigFromNode() const noexcept;
    rcl_interfaces::msg::SetParametersResult onSetParameters(const std::vector<rclcpp::Parameter>& parameters) noexcept;
    FrameID loadReferenceFrameId(const YAML::Node& sensors_root) const noexcept;
    std::map<FrameID, std::unique_ptr<Sensor>> loadSensorsFromConfig(const YAML::Node& sensors_root);
    std::map<BoardID, Board> loadBoardsFromConfig(const YAML::Node& board_root,
                                                  const std::map<FrameID, std::unique_ptr<Sensor>>& sensors) const;
    void bindCoreCallbacks() noexcept;
    void initPublishers() noexcept;
    void initSensorSubscriptions() noexcept;
    void updateCalibratedPreviewSubscriptions() noexcept;
    void initRequestSubscriptions() noexcept;

    /// Outputs
    void publishDetectionStatus() const noexcept;

    /// Helpers
    Pose getPoseFromTF(const std::string& from_frame_id, const std::string& to_frame_id) const noexcept;
    visualization_msgs::msg::Marker toRosMarker(const VisualizationMarker& marker_data,
                                                const rclcpp::Time& stamp) const noexcept;
    geometry_msgs::msg::TransformStamped toTransformStamped(const std::string& reference_frame_id,
                                                            const EstimatedPoseData& estimated_pose,
                                                            const rclcpp::Time& stamp) const noexcept;
    sensor_calib_msgs::msg::ResidualGroup toResidualGroup(const FramedResidualData& residual_group_data) const noexcept;
    Logger sensorLogger() const noexcept;

    /// Logging
    void log(LogLevel level, std::string category, std::string text) const noexcept;

    rclcpp::Node::SharedPtr node_;
    SensorCalib core_;

    rclcpp::Publisher<sensor_calib_msgs::msg::EstimatedPoses>::SharedPtr sensor_poses_pub_;
    rclcpp::Publisher<sensor_calib_msgs::msg::EstimatedPoses>::SharedPtr board_poses_pub_;
    rclcpp::Publisher<sensor_calib_msgs::msg::Residuals>::SharedPtr residuals_pub_;
    rclcpp::Publisher<sensor_calib_msgs::msg::Residuals>::SharedPtr overall_residuals_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Publisher<sensor_calib_msgs::msg::DetectionStati>::SharedPtr detection_status_pub_;
    rclcpp::Publisher<sensor_calib_msgs::msg::MeasurementIndices>::SharedPtr measurement_indices_pub_;
    rclcpp::Publisher<sensor_calib_msgs::msg::CameraIntrinsicsStates>::SharedPtr intrinsics_pub_;
    mutable std::map<FrameID, rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> debug_image_publishers_;
    mutable std::map<FrameID, sensor_msgs::msg::Image::SharedPtr> cached_debug_images_;

    int tf_init_attempts_{50};

    std::string yaml_dir_;
    tf2_ros::Buffer tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_transform_broadcaster_;
    rclcpp::Time last_publish_time_{0, 0, RCL_ROS_TIME};

    std::vector<rclcpp::SubscriptionBase::SharedPtr> sensor_subscribers_;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> preview_image_subscribers_;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> request_subscribers_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
    bool auto_measure_active_{false};
    rclcpp::TimerBase::SharedPtr auto_measure_timer_;
    std::map<FrameID, std::string> detector_topics_;
    std::map<FrameID, std::string> image_topics_;
};
