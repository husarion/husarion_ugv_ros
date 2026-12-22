cmake_minimum_required(VERSION 3.20)

# Handle superbuild first
option(USE_SUPERBUILD "Whether or not a superbuild should be invoked" ON)

if(USE_SUPERBUILD)
  project(SUPERBUILD NONE)
  include(cmake/SuperBuild.cmake)
  return()
else()
  project(husarion_ugv_diagnostics)
endif()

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
    husarion_ugv_msgs
    husarion_ugv_utils
    PkgConfig
    rclcpp
    std_msgs)

foreach(PACKAGE IN ITEMS ${PACKAGE_DEPENDENCIES})
  find_package(${PACKAGE} REQUIRED)
endforeach()

add_library(${PROJECT_NAME}_common INTERFACE)
target_include_directories(
  ${PROJECT_NAME}_common
  INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(
  ${PROJECT_NAME}_common
  INTERFACE ${diagnostic_msgs_TARGETS}
            diagnostic_updater::diagnostic_updater
            ${husarion_ugv_msgs_TARGETS}
            husarion_ugv_utils::husarion_ugv_utils
            ${geometry_msgs_TARGETS}
            rclcpp::rclcpp
            ${std_msgs_TARGETS})

set(CPPUPROFILE_PREFIX ${CMAKE_BINARY_DIR}/ep_cppuprofile/src/ep_cppuprofile)
set(ENV{PKG_CONFIG_PATH} "${CPPUPROFILE_PREFIX}/lib:$ENV{PKG_CONFIG_PATH}")

pkg_check_modules(CPPUPROFILE REQUIRED IMPORTED_TARGET cppuprofile)

generate_parameter_library(system_monitor_parameters
                           src/system_monitor_parameters.yaml)

generate_parameter_library(cmd_vel_source_monitor_parameters
                           src/cmd_vel_source_monitor_parameters.yaml)

add_executable(
  system_monitor_node
  src/main.cpp src/system_monitor_node.cpp src/cmd_vel_source_monitor_node.cpp
  src/cmd_vel_source_tracker.cpp)
target_include_directories(system_monitor_node
                           PRIVATE ${CMAKE_INSTALL_PREFIX}/include)
target_link_libraries(system_monitor_node ${PROJECT_NAME}_common)
target_link_libraries(system_monitor_node system_monitor_parameters
                      cmd_vel_source_monitor_parameters PkgConfig::CPPUPROFILE)

install(TARGETS system_monitor_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(ros_testing REQUIRED)

  # Unit tests
  ament_add_gmock(
    ${PROJECT_NAME}_test_system_monitor test/unit/test_system_monitor_node.cpp
    src/system_monitor_node.cpp)
  target_include_directories(${PROJECT_NAME}_test_system_monitor
                             PRIVATE ${CMAKE_INSTALL_PREFIX}/include)
  target_link_libraries(${PROJECT_NAME}_test_system_monitor
                        ${PROJECT_NAME}_common)
  target_link_libraries(${PROJECT_NAME}_test_system_monitor
                        system_monitor_parameters PkgConfig::CPPUPROFILE)

  ament_add_gmock(${PROJECT_NAME}_test_filesystem test/unit/test_filesystem.cpp)
  target_include_directories(${PROJECT_NAME}_test_filesystem
                             PRIVATE ${CMAKE_INSTALL_PREFIX}/include)
  target_link_libraries(${PROJECT_NAME}_test_filesystem ${PROJECT_NAME}_common)

  ament_add_gmock(
    ${PROJECT_NAME}_test_cmd_vel_source_monitor
    test/unit/test_cmd_vel_source_monitor.cpp
    src/cmd_vel_source_monitor_node.cpp src/cmd_vel_source_tracker.cpp)
  target_include_directories(${PROJECT_NAME}_test_cmd_vel_source_monitor
                             PRIVATE ${CMAKE_INSTALL_PREFIX}/include)
  target_link_libraries(
    ${PROJECT_NAME}_test_cmd_vel_source_monitor ${PROJECT_NAME}_common
    cmd_vel_source_monitor_parameters)

  # Integration tests
  option(TEST_INTEGRATION "Run integration tests" OFF)
  if(TEST_INTEGRATION)
    add_ros_test(test/integration/system_monitor_node.test.py)
  endif()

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
               "ROS_DOMAIN_ID=64;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
endif()

ament_export_dependencies(${PACKAGE_DEPENDENCIES})

ament_package()
