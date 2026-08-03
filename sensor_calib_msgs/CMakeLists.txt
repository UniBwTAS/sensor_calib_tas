cmake_minimum_required(VERSION 3.8)
project(sensor_calib_msgs)


if(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "1")

  find_package(catkin REQUIRED COMPONENTS
    roscpp
    rospy
    geometry_msgs
    std_msgs
    message_generation
  )

  add_message_files(DIRECTORY msg FILES
    CameraIntrinsics.msg
    CameraIntrinsicsState.msg
    CameraIntrinsicsStates.msg
    CartesianPointMeasurement.msg
    CartesianPointMeasurements.msg
    DetectionStati.msg
    DetectionStatus.msg
    EstimatedPoses.msg
    MeasurementIndex.msg
    MeasurementIndices.msg
    OptimizeIntrinsics.msg
    OptimizeIntrinsicsArray.msg
    OptimizeSensorPose.msg
    OptimizeSensorPoses.msg
    PolarPointMeasurement.msg
    PolarPointMeasurements.msg
    PoseUncertainty.msg
    Reset.msg
    ResetIntrinsics.msg
    Residual.msg
    ResidualGroup.msg
    Residuals.msg
    UseResidual.msg
    UseResiduals.msg
    UtmPoint.msg
  )

  generate_messages(DEPENDENCIES
    geometry_msgs
    std_msgs
  )

  catkin_package(CATKIN_DEPENDS message_runtime)

elseif(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "2")

  find_package(ament_cmake REQUIRED)
  find_package(rosidl_default_generators REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(builtin_interfaces REQUIRED)

  rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/CameraIntrinsics.msg"
    "msg/CameraIntrinsicsState.msg"
    "msg/CameraIntrinsicsStates.msg"
    "msg/CartesianPointMeasurement.msg"
    "msg/CartesianPointMeasurements.msg"
    "msg/DetectionStati.msg"
    "msg/DetectionStatus.msg"
    "msg/EstimatedPoses.msg"
    "msg/MeasurementIndex.msg"
    "msg/MeasurementIndices.msg"
    "msg/OptimizeIntrinsics.msg"
    "msg/OptimizeIntrinsicsArray.msg"
    "msg/OptimizeSensorPose.msg"
    "msg/OptimizeSensorPoses.msg"
    "msg/PolarPointMeasurement.msg"
    "msg/PolarPointMeasurements.msg"
    "msg/PoseUncertainty.msg"
    "msg/Reset.msg"
    "msg/ResetIntrinsics.msg"
    "msg/Residual.msg"
    "msg/ResidualGroup.msg"
    "msg/Residuals.msg"
    "msg/UseResidual.msg"
    "msg/UseResiduals.msg"
    "msg/UtmPoint.msg"
    DEPENDENCIES geometry_msgs std_msgs builtin_interfaces
  )

  ament_package()

else()
  message(FATAL_ERROR "ROS_VERSION not set to 1 or 2. Please source a ROS environment first.")
endif()
