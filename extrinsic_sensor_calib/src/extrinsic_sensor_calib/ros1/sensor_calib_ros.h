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

#include <dynamic_reconfigure/server.h>
#include <geometry_msgs/TransformStamped.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/Marker.h>

#include <sensor_calib_msgs/CameraIntrinsicsStates.h>
#include <sensor_calib_msgs/MeasurementIndex.h>
#include <sensor_calib_msgs/OptimizeIntrinsicsArray.h>
#include <sensor_calib_msgs/PoseUncertainty.h>
#include <sensor_calib_msgs/ResetIntrinsics.h>
#include <sensor_calib_msgs/OptimizeSensorPoses.h>
#include <sensor_calib_msgs/Reset.h>
#include <sensor_calib_msgs/ResidualGroup.h>
#include <sensor_calib_msgs/UseResiduals.h>

#include <extrinsic_sensor_calib/ExtrinsicSensorCalibConfig.h>

#include "../core/sensor_calib.h"

class SensorCalibROS
{
  public:
    SensorCalibROS(ros::NodeHandle& nh);

    /// Inputs
    void measureRequest(const std_msgs::Bool::ConstPtr& new_board_pose) noexcept;
    void removeLastMeasurementRequest(const std_msgs::Empty::ConstPtr&) noexcept;
    void solveRequest(const std_msgs::Empty::ConstPtr&) noexcept;
    void verifyRequest(const std_msgs::Empty::ConstPtr&) noexcept;
    void resetSensorPoseRequest(const sensor_calib_msgs::Reset::ConstPtr&) noexcept;
    void resetBoardPoseRequest(const sensor_calib_msgs::Reset::ConstPtr&) noexcept;
    void previewRequest(const std_msgs::Bool::ConstPtr&) noexcept;
    bool preview_active_{false};
    void updateUsedMeasurements(const sensor_calib_msgs::UseResiduals::ConstPtr&) noexcept;
    void updateOptimizedSensorPoses(const sensor_calib_msgs::OptimizeSensorPoses::ConstPtr&) noexcept;
    void updateOptimizedIntrinsics(const sensor_calib_msgs::OptimizeIntrinsicsArray::ConstPtr&) noexcept;
    void resetIntrinsicsRequest(const sensor_calib_msgs::ResetIntrinsics::ConstPtr&) noexcept;
    void computeUncertaintiesRequest(const std_msgs::Empty::ConstPtr&) noexcept;
    void writeCameraInfoYamlRequest(const std_msgs::String::ConstPtr& msg) noexcept;
    void autoMeasureRequest(const std_msgs::Bool::ConstPtr& msg) noexcept;
    void updateVisualizedMeasurement(const sensor_calib_msgs::MeasurementIndex::ConstPtr&) noexcept;
    void saveToFileRequest(const std_msgs::String::ConstPtr& msg) noexcept;
    void loadFromFileRequest(const std_msgs::String::ConstPtr& msg) noexcept;

    /// Outputs
    void publishResults() noexcept;
    void publishStatusMsg(const std::string& status_msg = "Idle") const noexcept;

  private:
    /// Init
    void reconfigure(extrinsic_sensor_calib::ExtrinsicSensorCalibConfig& config, uint32_t level);
    void bindCoreCallbacks() noexcept;
    FrameID loadReferenceFrameId() const noexcept;
    std::map<FrameID, std::unique_ptr<Sensor>> loadSensorsFromConfig();
    std::map<BoardID, Board> loadBoardsFromParameters(const std::map<FrameID, std::unique_ptr<Sensor>>& sensors) const;
    void initPublishers() noexcept;
    void initSensorSubscriptions() noexcept;
    void updateCalibratedPreviewSubscriptions() noexcept;
    void initRequestSubscriptions() noexcept;

    /// Outputs
    void publishDetectionStatus() const noexcept;

    /// Helpers
    Pose getPoseFromTF(const std::string& from_frame_id, const std::string& to_frame_id) const noexcept;
    visualization_msgs::Marker toRosMarker(const VisualizationMarker& marker_data,
                                           const ros::Time& stamp) const noexcept;
    geometry_msgs::TransformStamped toTransformStamped(const std::string& reference_frame_id,
                                                       const EstimatedPoseData& estimated_pose,
                                                       const ros::Time& stamp) const noexcept;
    sensor_calib_msgs::ResidualGroup toResidualGroup(const FramedResidualData& residual_group_data) const noexcept;
    Logger sensorLogger() const noexcept;

    /// Logging
    void log(LogLevel level, std::string category, std::string text) const noexcept;

    SensorCalib core_;

    ros::Publisher sensor_poses_pub_;
    ros::Publisher board_poses_pub_;
    ros::Publisher residuals_pub_;
    ros::Publisher overall_residuals_pub_;
    ros::Publisher status_pub_;
    ros::Publisher marker_pub_;
    ros::Publisher detection_status_pub_;
    ros::Publisher measurement_indices_pub_;
    ros::Publisher intrinsics_pub_;
    bool auto_measure_active_{false};
    ros::Timer auto_measure_timer_;
    mutable std::map<FrameID, ros::Publisher> debug_image_publishers_;

    int tf_init_attempts_{50};

    std::string yaml_dir_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_{tf_buffer_};
    tf2_ros::StaticTransformBroadcaster static_transform_broadcaster_;
    ros::Time last_publish_time_;

    ros::NodeHandle nh_;
    std::vector<ros::Subscriber> sensor_subscribers_;
    std::vector<ros::Subscriber> preview_image_subscribers_;
    std::vector<ros::Subscriber> request_subscribers_;
    dynamic_reconfigure::Server<extrinsic_sensor_calib::ExtrinsicSensorCalibConfig> reconfigure_server_;
    std::map<FrameID, std::string> detector_topics_;
    std::map<FrameID, std::string> image_topics_;
};
