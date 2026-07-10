cmake_minimum_required(VERSION 3.9)
project(radar_target_detection)

add_compile_options(-std=c++17)

find_package(Eigen3 REQUIRED)

if(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "1")
  find_package(catkin REQUIRED COMPONENTS
    roscpp
    dynamic_reconfigure
    radar_msgs
    sensor_calib_msgs
    visualization_msgs)

  generate_dynamic_reconfigure_options(cfg/DopplerSimulator.cfg)

  catkin_package(CATKIN_DEPENDS
    roscpp
    dynamic_reconfigure
    radar_msgs
    sensor_calib_msgs
    visualization_msgs)

  include_directories(
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS})

  add_executable(doppler_simulator
    src/doppler_simulator/core/doppler_simulator.cpp
    src/doppler_simulator/doppler_simulator_node_ros1.cpp
    src/doppler_simulator/ros1/doppler_simulator_ros.cpp)

  add_dependencies(doppler_simulator ${PROJECT_NAME}_gencfg)

  target_link_libraries(doppler_simulator ${catkin_LIBRARIES})

  install(TARGETS doppler_simulator
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
elseif(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(sensor_calib_msgs REQUIRED)
  find_package(radar_msgs REQUIRED)
  find_package(visualization_msgs REQUIRED)
  find_package(yaml-cpp REQUIRED)

  add_executable(doppler_simulator_ros2
    src/doppler_simulator/core/doppler_simulator.cpp
    src/doppler_simulator/ros2/doppler_simulator_ros.cpp
    src/doppler_simulator/doppler_simulator_node_ros2.cpp)

  target_include_directories(doppler_simulator_ros2 PRIVATE
    src/doppler_simulator/core
    src/doppler_simulator/ros2
    ${EIGEN3_INCLUDE_DIRS})
  target_compile_features(doppler_simulator_ros2 PRIVATE cxx_std_17)

  ament_target_dependencies(doppler_simulator_ros2
    rclcpp
    sensor_calib_msgs
    radar_msgs
    visualization_msgs)
  target_link_libraries(doppler_simulator_ros2 yaml-cpp)

  install(TARGETS doppler_simulator_ros2 DESTINATION lib/${PROJECT_NAME})
  ament_package()
else()
  message(FATAL_ERROR "ROS_VERSION not set to 1 or 2. Please source a ROS environment first.")
endif()
