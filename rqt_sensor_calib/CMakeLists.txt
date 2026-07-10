cmake_minimum_required(VERSION 3.8)
project(rqt_sensor_calib)

if(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "1")
  find_package(catkin REQUIRED)
  catkin_package()
  catkin_python_setup()

  install(PROGRAMS scripts/rqt_sensor_calib
      DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  install(DIRECTORY resource src
      DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
  install(FILES plugin.xml setup.py
      DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

elseif(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "2")
  find_package(ament_cmake REQUIRED)
  find_package(ament_cmake_python REQUIRED)
  find_package(pluginlib REQUIRED)

  ament_python_install_package(rqt_sensor_calib
      PACKAGE_DIR src/rqt_sensor_calib)

  install(PROGRAMS scripts/rqt_sensor_calib
      DESTINATION lib/${PROJECT_NAME})
  install(FILES plugin.xml
      DESTINATION share/${PROJECT_NAME})
  install(DIRECTORY resource
      DESTINATION share/${PROJECT_NAME})

  pluginlib_export_plugin_description_file(rqt_gui plugin.xml)
  ament_package()
else()
  message(FATAL_ERROR "ROS_VERSION not set.")
endif()
