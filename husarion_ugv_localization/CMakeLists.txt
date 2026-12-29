cmake_minimum_required(VERSION 3.20)
project(husarion_ugv_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wold-style-cast)
endif()

option(HUSARION_WERROR "Treat compiler warnings as errors (CI)" OFF)
set(CMAKE_COMPILE_WARNING_AS_ERROR ${HUSARION_WERROR})

set(PACKAGE_DEPENDENCIES
    ament_cmake
    diagnostic_msgs
    diagnostic_updater
    generate_parameter_library
    geometry_msgs
    nav_msgs
    rclcpp
    robot_localization
    sensor_msgs
    std_msgs
    std_srvs
    tf2
    tf2_ros)

foreach(PACKAGE IN ITEMS ${PACKAGE_DEPENDENCIES})
  find_package(${PACKAGE} REQUIRED)
endforeach()

# GeographicLib installs FindGeographicLib.cmake to this non-standard location
list(APPEND CMAKE_MODULE_PATH "/usr/share/cmake/geographiclib/")
find_package(GeographicLib REQUIRED)

add_library(
  localization_core STATIC src/geo_map_frame.cpp src/heading_alignment.cpp
                           src/stationary_detector.cpp)
target_include_directories(
  localization_core
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
         ${GeographicLib_INCLUDE_DIRS})
target_link_libraries(localization_core ${GeographicLib_LIBRARIES})

generate_parameter_library(gps_localization_parameters
                           src/gps_localization_parameters.yaml)

add_executable(gps_localization src/gps_localization.cpp
                                src/gps_localization_node.cpp)
target_link_libraries(
  gps_localization
  localization_core
  gps_localization_parameters
  diagnostic_updater::diagnostic_updater
  rclcpp::rclcpp
  ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${robot_localization_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros)

generate_parameter_library(zero_velocity_detector_parameters
                           src/zero_velocity_detector_parameters.yaml)

add_executable(zero_velocity_detector src/zero_velocity_detector.cpp
                                      src/zero_velocity_detector_node.cpp)
target_link_libraries(
  zero_velocity_detector
  localization_core
  zero_velocity_detector_parameters
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS})

install(TARGETS gps_localization zero_velocity_detector
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

install(
  PROGRAMS scripts/nmea_socket_driver.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME nmea_socket_driver)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(${PROJECT_NAME}_test_heading_alignment
                  test/test_heading_alignment.cpp)
  target_link_libraries(${PROJECT_NAME}_test_heading_alignment
                        localization_core)

  ament_add_gtest(${PROJECT_NAME}_test_geo_map_frame
                  test/test_geo_map_frame.cpp)
  target_link_libraries(${PROJECT_NAME}_test_geo_map_frame localization_core)

  ament_add_gtest(${PROJECT_NAME}_test_stationary_detector
                  test/test_stationary_detector.cpp)
  target_link_libraries(${PROJECT_NAME}_test_stationary_detector
                        localization_core)

  ament_add_gtest(
    ${PROJECT_NAME}_test_gps_localization_node
    test/test_gps_localization_node.cpp src/gps_localization_node.cpp TIMEOUT
    120)
  target_link_libraries(
    ${PROJECT_NAME}_test_gps_localization_node
    localization_core
    gps_localization_parameters
    diagnostic_updater::diagnostic_updater
    rclcpp::rclcpp
    ${diagnostic_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${robot_localization_TARGETS}
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS}
    tf2::tf2
    tf2_ros::tf2_ros)

  ament_add_pytest_test(${PROJECT_NAME}_test_nmea_socket_driver
                        test/test_nmea_socket_driver.py)

  # colcon tests packages in parallel. A DDS domain per package keeps one
  # package's test topics and services from reaching another's (IDs 61-69 across
  # this repository).
  get_property(
    package_tests
    DIRECTORY
    PROPERTY TESTS)
  set_tests_properties(
    ${package_tests}
    PROPERTIES ENVIRONMENT
               "ROS_DOMAIN_ID=67;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
endif()

ament_package()
