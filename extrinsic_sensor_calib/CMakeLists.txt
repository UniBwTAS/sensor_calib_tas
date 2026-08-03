cmake_minimum_required(VERSION 3.8)
project(extrinsic_sensor_calib)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(EXTRINSIC_SENSOR_CALIB_CORE_SOURCES
    src/extrinsic_sensor_calib/core/board.cpp
    src/extrinsic_sensor_calib/core/covariance.cpp
    src/extrinsic_sensor_calib/core/sensor_calib.cpp
    src/extrinsic_sensor_calib/core/sensors/sensor.cpp
    src/extrinsic_sensor_calib/core/sensors/image_2d.cpp
    src/extrinsic_sensor_calib/core/sensors/cartesian_3d.cpp
    src/extrinsic_sensor_calib/core/sensors/polar_3d.cpp
)

find_package(Ceres REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization)
find_package(yaml-cpp REQUIRED)

if(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "1")
    find_package(catkin REQUIRED COMPONENTS
        roscpp
        dynamic_reconfigure
        std_srvs
        std_msgs
        geometry_msgs
        sensor_msgs
        visualization_msgs
        image_geometry
        tf2
        tf2_ros
        cv_bridge
        apriltags_msgs
        sensor_calib_msgs
        eigen_conversions)

    generate_dynamic_reconfigure_options(cfg/ExtrinsicSensorCalib.cfg)

    catkin_package(
        LIBRARIES extrinsic_sensor_calib_core extrinsic_sensor_calib_ros1
        CATKIN_DEPENDS
            roscpp
            dynamic_reconfigure
            std_srvs
            std_msgs
            geometry_msgs
            sensor_msgs
            visualization_msgs
            image_geometry
            tf2
            tf2_ros
            cv_bridge
            apriltags_msgs
            sensor_calib_msgs
            eigen_conversions)

    set(EXTRINSIC_SENSOR_CALIB_ROS1_SOURCES
        src/extrinsic_sensor_calib/ros1/sensor_calib_ros.cpp)

    include_directories(
        include
        src
        ${catkin_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
        ${Boost_INCLUDE_DIR}
        ${EIGEN3_INCLUDE_DIRS})

    add_library(extrinsic_sensor_calib_core ${EXTRINSIC_SENSOR_CALIB_CORE_SOURCES})
    target_link_libraries(extrinsic_sensor_calib_core
        ${OpenCV_LIBRARIES}
        ${CERES_LIBRARIES}
        ${Boost_LIBRARIES}
        yaml-cpp
        glog lapack blas cxsparse cholmod umfpack ${SUITESPARSE_LIBRARIES} gflags)


    add_library(extrinsic_sensor_calib_ros1 ${EXTRINSIC_SENSOR_CALIB_ROS1_SOURCES})
    add_dependencies(extrinsic_sensor_calib_ros1 ${PROJECT_NAME}_gencfg)
    target_link_libraries(extrinsic_sensor_calib_ros1
        extrinsic_sensor_calib_core
        ${catkin_LIBRARIES})

    add_executable(extrinsic_sensor_calib src/extrinsic_sensor_calib/sensor_calib_node_ros1.cpp)
    target_link_libraries(extrinsic_sensor_calib extrinsic_sensor_calib_ros1)

    install(TARGETS extrinsic_sensor_calib_core extrinsic_sensor_calib_ros1 extrinsic_sensor_calib
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

elseif(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "2")
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(rcl_interfaces REQUIRED)
    find_package(tf2 REQUIRED)
    find_package(tf2_ros REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(sensor_msgs REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(visualization_msgs REQUIRED)
    find_package(cv_bridge REQUIRED)
    find_package(image_geometry REQUIRED)
    find_package(apriltags_msgs REQUIRED)
    find_package(sensor_calib_msgs REQUIRED)
    find_package(ament_index_cpp REQUIRED)
    find_package(yaml-cpp REQUIRED)

    set(EXTRINSIC_SENSOR_CALIB_ROS2_SOURCES
        src/extrinsic_sensor_calib/ros2/sensor_calib_ros.cpp)

    add_library(extrinsic_sensor_calib_core SHARED ${EXTRINSIC_SENSOR_CALIB_CORE_SOURCES})
    target_include_directories(extrinsic_sensor_calib_core PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${EIGEN3_INCLUDE_DIRS})
    target_link_libraries(extrinsic_sensor_calib_core
        ${OpenCV_LIBRARIES}
        Ceres::ceres
        Boost::serialization
        yaml-cpp)


    add_library(extrinsic_sensor_calib_ros2 SHARED ${EXTRINSIC_SENSOR_CALIB_ROS2_SOURCES})
    target_include_directories(extrinsic_sensor_calib_ros2 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(extrinsic_sensor_calib_ros2
        extrinsic_sensor_calib_core
        yaml-cpp)
    ament_target_dependencies(extrinsic_sensor_calib_ros2
        rclcpp
        rcl_interfaces
        tf2
        tf2_ros
        std_msgs
        sensor_msgs
        geometry_msgs
        visualization_msgs
        cv_bridge
        image_geometry
        apriltags_msgs
        sensor_calib_msgs
        ament_index_cpp)

    add_executable(extrinsic_sensor_calib_node_ros2 src/extrinsic_sensor_calib/sensor_calib_node_ros2.cpp)
    target_link_libraries(extrinsic_sensor_calib_node_ros2 extrinsic_sensor_calib_ros2)
    ament_target_dependencies(extrinsic_sensor_calib_node_ros2 rclcpp)

    set_target_properties(extrinsic_sensor_calib_node_ros2 PROPERTIES
        INSTALL_RPATH "\$ORIGIN/../"
        BUILD_WITH_INSTALL_RPATH TRUE)

    install(TARGETS extrinsic_sensor_calib_core extrinsic_sensor_calib_ros2
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin)

    install(TARGETS extrinsic_sensor_calib_node_ros2
        DESTINATION lib/${PROJECT_NAME})

    install(DIRECTORY
        config
        launch
        DESTINATION share/${PROJECT_NAME})

    install(DIRECTORY
        ../demo
        DESTINATION share/${PROJECT_NAME})

    ament_package()
else()
    message(FATAL_ERROR "ROS_VERSION not set to 1 or 2. Please source a ROS environment first.")
endif()
