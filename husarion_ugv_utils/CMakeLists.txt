cmake_minimum_required(VERSION 3.20)
project(husarion_ugv_utils)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wold-style-cast)
endif()

option(HUSARION_WERROR "Treat compiler warnings as errors (CI)" OFF)
set(CMAKE_COMPILE_WARNING_AS_ERROR ${HUSARION_WERROR})

set(PACKAGE_DEPENDENCIES
    ament_cmake
    ament_cmake_python
    diagnostic_updater
    realtime_tools
    rclcpp
    std_msgs
    yaml-cpp)

foreach(PACKAGE IN ITEMS ${PACKAGE_DEPENDENCIES})
  find_package(${PACKAGE} REQUIRED)
endforeach()

add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(
  ${PROJECT_NAME}
  INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(
  ${PROJECT_NAME}
  INTERFACE diagnostic_updater::diagnostic_updater
            realtime_tools::realtime_tools rclcpp::rclcpp ${std_msgs_TARGETS}
            yaml-cpp::yaml-cpp)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

install(PROGRAMS scripts/flatten_ros_params scripts/render_template
        DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_pytest_test(${PROJECT_NAME}_test_logging
                        test/python/test_logging.py)

  ament_add_pytest_test(${PROJECT_NAME}_test_config_file
                        test/python/test_config_file.py)

  ament_add_pytest_test(${PROJECT_NAME}_test_flatten_ros_params
                        test/python/test_flatten_ros_params.py)

  ament_add_gtest(${PROJECT_NAME}_test_common_utilities
                  test/test_common_utilities.cpp)
  target_link_libraries(${PROJECT_NAME}_test_common_utilities ${PROJECT_NAME})

  ament_add_gtest(${PROJECT_NAME}_test_diagnostics test/test_diagnostics.cpp)
  target_link_libraries(${PROJECT_NAME}_test_diagnostics ${PROJECT_NAME})

  ament_add_gtest(${PROJECT_NAME}_test_moving_average
                  test/test_moving_average.cpp)
  target_link_libraries(${PROJECT_NAME}_test_moving_average ${PROJECT_NAME})

  ament_add_gtest(${PROJECT_NAME}_test_test_utils test/test_test_utils.cpp)
  target_link_libraries(${PROJECT_NAME}_test_test_utils ${PROJECT_NAME})

  ament_add_gtest(${PROJECT_NAME}_test_ros_utils test/test_ros_utils.cpp)
  target_link_libraries(${PROJECT_NAME}_test_ros_utils ${PROJECT_NAME})

  ament_add_gtest(${PROJECT_NAME}_test_ros_test_utils
                  test/test_ros_test_utils.cpp)
  target_link_libraries(${PROJECT_NAME}_test_ros_test_utils ${PROJECT_NAME})

  ament_add_gtest(${PROJECT_NAME}_test_yaml_utils test/test_yaml_utils.cpp)
  target_link_libraries(${PROJECT_NAME}_test_yaml_utils ${PROJECT_NAME})

  ament_add_gtest(${PROJECT_NAME}_test_configure_rt test/test_configure_rt.cpp)
  target_link_libraries(${PROJECT_NAME}_test_configure_rt ${PROJECT_NAME})

  ament_add_gtest(${PROJECT_NAME}_test_networking_utils
                  test/test_networking_utils.cpp)
  target_link_libraries(${PROJECT_NAME}_test_networking_utils ${PROJECT_NAME})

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
               "ROS_DOMAIN_ID=69;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
endif()

ament_export_dependencies(${PACKAGE_DEPENDENCIES})
ament_export_include_directories(include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})

ament_package()
