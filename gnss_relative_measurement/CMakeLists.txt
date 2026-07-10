cmake_minimum_required(VERSION 3.9)
project(gnss_relative_measurement)

add_compile_options(-std=c++17)

find_package(Eigen3 REQUIRED)

# GeographicLib: no reliable CMake config/module is on the default search path,
# and find_library's REQUIRED flag is unavailable on Noetic's CMake 3.16, so
# locate it manually.
find_library(GeographicLib_LIBRARIES NAMES GeographicLib Geographic)
find_path(GeographicLib_INCLUDE_DIRS NAMES GeographicLib/UTMUPS.hpp)
if(NOT GeographicLib_LIBRARIES OR NOT GeographicLib_INCLUDE_DIRS)
  message(FATAL_ERROR "GeographicLib not found - install libgeographiclib-dev")
endif()

if(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "1")
  find_package(catkin REQUIRED COMPONENTS
    roscpp
    sensor_msgs
    geometry_msgs
    std_msgs
    nav_msgs
    visualization_msgs
    tf2_ros
    sensor_calib_msgs)

  catkin_package(CATKIN_DEPENDS
    roscpp sensor_msgs geometry_msgs std_msgs nav_msgs visualization_msgs tf2_ros sensor_calib_msgs)

  include_directories(
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
    ${GeographicLib_INCLUDE_DIRS})

  add_executable(navsat_to_ins_frame
    src/navsat_to_ins_frame/core/navsat_to_ins_frame.cpp
    src/navsat_to_ins_frame/ros1/navsat_to_ins_frame_ros.cpp
    src/navsat_to_ins_frame/navsat_to_ins_frame_node_ros1.cpp)
  target_include_directories(navsat_to_ins_frame PRIVATE
    src/navsat_to_ins_frame/core
    src/navsat_to_ins_frame/ros1)
  target_link_libraries(navsat_to_ins_frame ${catkin_LIBRARIES} ${GeographicLib_LIBRARIES})
  install(TARGETS navsat_to_ins_frame RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

  add_executable(navsat_to_local_utm
    src/navsat_to_local_utm/core/navsat_to_local_utm.cpp
    src/navsat_to_local_utm/ros1/navsat_to_local_utm_ros.cpp
    src/navsat_to_local_utm/navsat_to_local_utm_node_ros1.cpp)
  target_include_directories(navsat_to_local_utm PRIVATE
    src/navsat_to_local_utm/core
    src/navsat_to_local_utm/ros1)
  target_link_libraries(navsat_to_local_utm ${catkin_LIBRARIES} ${GeographicLib_LIBRARIES})
  install(TARGETS navsat_to_local_utm RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

  # standstill_orientation_freezer needs vehicle_msgs (internal, not part of the
  # public release), so only build it where vehicle_msgs is available.
  find_package(vehicle_msgs QUIET)
  if(vehicle_msgs_FOUND)
    add_executable(standstill_orientation_freezer
      src/standstill_orientation_freezer/core/standstill_orientation_freezer.cpp
      src/standstill_orientation_freezer/ros1/standstill_orientation_freezer_ros.cpp
      src/standstill_orientation_freezer/standstill_orientation_freezer_node_ros1.cpp)
    target_include_directories(standstill_orientation_freezer PRIVATE
      src/standstill_orientation_freezer/core
      src/standstill_orientation_freezer/ros1
      ${vehicle_msgs_INCLUDE_DIRS})
    target_link_libraries(standstill_orientation_freezer ${catkin_LIBRARIES} ${vehicle_msgs_LIBRARIES})
    install(TARGETS standstill_orientation_freezer RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  else()
    message(STATUS "vehicle_msgs not found - skipping standstill_orientation_freezer")
  endif()
elseif(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(visualization_msgs REQUIRED)
  find_package(sensor_calib_msgs REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(yaml-cpp REQUIRED)

  add_executable(navsat_to_ins_frame_ros2
    src/navsat_to_ins_frame/core/navsat_to_ins_frame.cpp
    src/navsat_to_ins_frame/ros2/navsat_to_ins_frame_ros.cpp
    src/navsat_to_ins_frame/navsat_to_ins_frame_node_ros2.cpp)
  target_include_directories(navsat_to_ins_frame_ros2 PRIVATE
    src/navsat_to_ins_frame/core
    src/navsat_to_ins_frame/ros2
    ${EIGEN3_INCLUDE_DIRS}
    ${GeographicLib_INCLUDE_DIRS})
  target_compile_features(navsat_to_ins_frame_ros2 PRIVATE cxx_std_17)
  ament_target_dependencies(navsat_to_ins_frame_ros2
    rclcpp sensor_msgs geometry_msgs std_msgs visualization_msgs sensor_calib_msgs)
  target_link_libraries(navsat_to_ins_frame_ros2 yaml-cpp ${GeographicLib_LIBRARIES})
  install(TARGETS navsat_to_ins_frame_ros2 DESTINATION lib/${PROJECT_NAME})

  add_executable(navsat_to_local_utm_ros2
    src/navsat_to_local_utm/core/navsat_to_local_utm.cpp
    src/navsat_to_local_utm/ros2/navsat_to_local_utm_ros.cpp
    src/navsat_to_local_utm/navsat_to_local_utm_node_ros2.cpp)
  target_include_directories(navsat_to_local_utm_ros2 PRIVATE
    src/navsat_to_local_utm/core
    src/navsat_to_local_utm/ros2
    ${GeographicLib_INCLUDE_DIRS})
  target_compile_features(navsat_to_local_utm_ros2 PRIVATE cxx_std_17)
  ament_target_dependencies(navsat_to_local_utm_ros2
    rclcpp sensor_msgs geometry_msgs std_msgs visualization_msgs tf2_ros sensor_calib_msgs)
  target_link_libraries(navsat_to_local_utm_ros2 yaml-cpp ${GeographicLib_LIBRARIES})
  install(TARGETS navsat_to_local_utm_ros2 DESTINATION lib/${PROJECT_NAME})

  # standstill_orientation_freezer needs vehicle_msgs (internal, not part of the
  # public release), so only build it where vehicle_msgs is available.
  find_package(vehicle_msgs QUIET)
  if(vehicle_msgs_FOUND)
    add_executable(standstill_orientation_freezer_ros2
      src/standstill_orientation_freezer/core/standstill_orientation_freezer.cpp
      src/standstill_orientation_freezer/ros2/standstill_orientation_freezer_ros.cpp
      src/standstill_orientation_freezer/standstill_orientation_freezer_node_ros2.cpp)
    target_include_directories(standstill_orientation_freezer_ros2 PRIVATE
      src/standstill_orientation_freezer/core
      src/standstill_orientation_freezer/ros2)
    target_compile_features(standstill_orientation_freezer_ros2 PRIVATE cxx_std_17)
    ament_target_dependencies(standstill_orientation_freezer_ros2
      rclcpp nav_msgs geometry_msgs vehicle_msgs)
    install(TARGETS standstill_orientation_freezer_ros2 DESTINATION lib/${PROJECT_NAME})
  else()
    message(STATUS "vehicle_msgs not found - skipping standstill_orientation_freezer_ros2")
  endif()

  ament_package()
else()
  message(FATAL_ERROR "ROS_VERSION not set to 1 or 2. Please source a ROS environment first.")
endif()
