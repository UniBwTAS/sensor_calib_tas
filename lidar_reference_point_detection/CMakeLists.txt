cmake_minimum_required(VERSION 3.9)
project(lidar_reference_point_detection)

add_compile_options(-std=c++17)

find_package(Ceres REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters kdtree segmentation features)

if(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "1")
  find_package(catkin REQUIRED COMPONENTS
    roscpp
    dynamic_reconfigure
    pcl_ros
    tf2_ros
    sensor_calib_msgs
    visualization_msgs)

  generate_dynamic_reconfigure_options(cfg/HolePatternDetector.cfg)

  catkin_package(CATKIN_DEPENDS
    roscpp
    dynamic_reconfigure
    pcl_ros
    tf2_ros
    sensor_calib_msgs
    visualization_msgs)

  include_directories(
    ${catkin_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS})

  add_executable(hole_pattern_detector
    src/hole_pattern_detector/core/hole_pattern_detector_core.cpp
    src/hole_pattern_detector/hole_pattern_detector_node_ros1.cpp
    src/hole_pattern_detector/ros1/hole_pattern_detector_ros.cpp)

  add_dependencies(hole_pattern_detector ${PROJECT_NAME}_gencfg)

  target_link_libraries(hole_pattern_detector
    ${catkin_LIBRARIES}
    ${PCL_LIBRARIES}
    ${CERES_LIBRARIES})

  install(TARGETS hole_pattern_detector
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
elseif(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(sensor_calib_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(tf2_eigen REQUIRED)
  find_package(visualization_msgs REQUIRED)
  find_package(yaml-cpp REQUIRED)

  add_executable(hole_pattern_detector_ros2
    src/hole_pattern_detector/core/hole_pattern_detector_core.cpp
    src/hole_pattern_detector/ros2/hole_pattern_detector_ros.cpp
    src/hole_pattern_detector/hole_pattern_detector_node_ros2.cpp)

  target_include_directories(hole_pattern_detector_ros2 PRIVATE
    ${PCL_INCLUDE_DIRS}
    src/hole_pattern_detector/ros2
    src/hole_pattern_detector/core)
  target_compile_features(hole_pattern_detector_ros2 PRIVATE cxx_std_17)

  ament_target_dependencies(hole_pattern_detector_ros2
    rclcpp
    sensor_msgs
    sensor_calib_msgs
    geometry_msgs
    tf2_ros
    tf2_eigen
    visualization_msgs)
  target_link_libraries(hole_pattern_detector_ros2
    ${PCL_LIBRARIES}
    ${CERES_LIBRARIES}
    yaml-cpp)

  install(TARGETS hole_pattern_detector_ros2 DESTINATION lib/${PROJECT_NAME})
  ament_package()
else()
  message(FATAL_ERROR "ROS_VERSION not set to 1 or 2. Please source a ROS environment first.")
endif()
