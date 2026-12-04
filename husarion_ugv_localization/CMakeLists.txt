cmake_minimum_required(VERSION 3.20)
project(husarion_ugv_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wold-style-cast)
endif()

set(PACKAGE_DEPENDENCIES
    ament_cmake
    generate_parameter_library
    geometry_msgs
    nav_msgs
    rclcpp
    sensor_msgs
    std_msgs)

foreach(PACKAGE IN ITEMS ${PACKAGE_DEPENDENCIES})
  find_package(${PACKAGE} REQUIRED)
endforeach()

add_library(localization_core STATIC src/stationary_detector.cpp)
target_include_directories(
  localization_core
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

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

install(TARGETS zero_velocity_detector DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

install(
  PROGRAMS scripts/nmea_socket_driver.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME nmea_socket_driver)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(${PROJECT_NAME}_test_stationary_detector
                  test/test_stationary_detector.cpp)
  target_link_libraries(${PROJECT_NAME}_test_stationary_detector
                        localization_core)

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
