cmake_minimum_required(VERSION 3.20)
project(husarion_ugv_battery)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wold-style-cast)
endif()

option(HUSARION_WERROR "Treat compiler warnings as errors (CI)" OFF)
set(CMAKE_COMPILE_WARNING_AS_ERROR ${HUSARION_WERROR})

set(PACKAGE_DEPENDENCIES
    ament_cmake
    diagnostic_updater
    generate_parameter_library
    husarion_ugv_msgs
    husarion_ugv_utils
    rclcpp
    sensor_msgs
    wibotic_msgs
    yaml-cpp)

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
  INTERFACE diagnostic_updater::diagnostic_updater
            ${husarion_ugv_msgs_TARGETS}
            husarion_ugv_utils::husarion_ugv_utils
            rclcpp::rclcpp
            ${sensor_msgs_TARGETS}
            ${wibotic_msgs_TARGETS}
            yaml-cpp::yaml-cpp)

add_executable(
  battery_driver_node
  src/main.cpp
  src/battery_driver_node.cpp
  src/battery/adc_battery.cpp
  src/battery/roboteq_battery.cpp
  src/battery_publisher/battery_publisher.cpp
  src/wireless_charger.cpp
  src/battery_publisher/dual_battery_publisher.cpp
  src/battery_publisher/single_battery_publisher.cpp
  src/protection/protection_publisher.cpp
  src/protection/uvp_detector.cpp
  src/protection/uvp_parameters.cpp)
target_link_libraries(battery_driver_node ${PROJECT_NAME}_common)

generate_parameter_library(battery_parameters src/battery_parameters.yaml)
target_link_libraries(battery_driver_node battery_parameters yaml-cpp)

install(TARGETS battery_driver_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(${PROJECT_NAME}_test_adc_data_reader
                  test/test_adc_data_reader.cpp)
  target_link_libraries(${PROJECT_NAME}_test_adc_data_reader
                        ${PROJECT_NAME}_common)

  ament_add_gtest(${PROJECT_NAME}_test_wireless_charger
                  test/test_wireless_charger.cpp src/wireless_charger.cpp)
  target_link_libraries(${PROJECT_NAME}_test_wireless_charger
                        ${PROJECT_NAME}_common)

  ament_add_gtest(${PROJECT_NAME}_test_battery test/battery/test_battery.cpp)
  target_link_libraries(${PROJECT_NAME}_test_battery ${PROJECT_NAME}_common)

  ament_add_gtest(${PROJECT_NAME}_test_adc_battery
                  test/battery/test_adc_battery.cpp src/battery/adc_battery.cpp)
  target_link_libraries(${PROJECT_NAME}_test_adc_battery ${PROJECT_NAME}_common)

  ament_add_gtest(
    ${PROJECT_NAME}_test_roboteq_battery test/battery/test_roboteq_battery.cpp
    src/battery/roboteq_battery.cpp)
  target_link_libraries(${PROJECT_NAME}_test_roboteq_battery
                        ${PROJECT_NAME}_common)

  ament_add_gtest(
    ${PROJECT_NAME}_test_battery_publisher
    test/battery_publisher/test_battery_publisher.cpp
    src/battery_publisher/battery_publisher.cpp src/wireless_charger.cpp)
  target_link_libraries(${PROJECT_NAME}_test_battery_publisher
                        ${PROJECT_NAME}_common)
  target_link_libraries(${PROJECT_NAME}_test_battery_publisher
                        battery_parameters)

  ament_add_gtest(
    ${PROJECT_NAME}_test_single_battery_publisher
    test/battery_publisher/test_single_battery_publisher.cpp
    src/battery/adc_battery.cpp
    src/battery_publisher/battery_publisher.cpp
    src/wireless_charger.cpp
    src/battery_publisher/single_battery_publisher.cpp)
  target_link_libraries(${PROJECT_NAME}_test_single_battery_publisher
                        ${PROJECT_NAME}_common)
  target_link_libraries(${PROJECT_NAME}_test_single_battery_publisher
                        battery_parameters)

  ament_add_gtest(
    ${PROJECT_NAME}_test_dual_battery_publisher
    test/battery_publisher/test_dual_battery_publisher.cpp
    src/battery/adc_battery.cpp
    src/battery_publisher/battery_publisher.cpp
    src/wireless_charger.cpp
    src/battery_publisher/dual_battery_publisher.cpp)
  target_link_libraries(${PROJECT_NAME}_test_dual_battery_publisher
                        ${PROJECT_NAME}_common)
  target_link_libraries(${PROJECT_NAME}_test_dual_battery_publisher
                        battery_parameters)

  ament_add_gtest(
    ${PROJECT_NAME}_test_battery_driver_node_adc_dual
    test/test_battery_driver_node_adc_dual.cpp
    src/battery/adc_battery.cpp
    src/battery_driver_node.cpp
    src/battery_publisher/battery_publisher.cpp
    src/wireless_charger.cpp
    src/battery_publisher/dual_battery_publisher.cpp
    src/battery_publisher/single_battery_publisher.cpp
    src/battery/roboteq_battery.cpp
    src/protection/protection_publisher.cpp
    src/protection/uvp_detector.cpp
    src/protection/uvp_parameters.cpp)
  target_include_directories(${PROJECT_NAME}_test_battery_driver_node_adc_dual
                             PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
  target_link_libraries(${PROJECT_NAME}_test_battery_driver_node_adc_dual
                        ${PROJECT_NAME}_common)
  target_link_libraries(${PROJECT_NAME}_test_battery_driver_node_adc_dual
                        battery_parameters yaml-cpp)

  ament_add_gtest(
    ${PROJECT_NAME}_test_battery_driver_node_adc_single
    test/test_battery_driver_node_adc_single.cpp
    src/battery/adc_battery.cpp
    src/battery_driver_node.cpp
    src/battery_publisher/battery_publisher.cpp
    src/wireless_charger.cpp
    src/battery_publisher/dual_battery_publisher.cpp
    src/battery_publisher/single_battery_publisher.cpp
    src/battery/roboteq_battery.cpp
    src/protection/protection_publisher.cpp
    src/protection/uvp_detector.cpp
    src/protection/uvp_parameters.cpp)
  target_include_directories(${PROJECT_NAME}_test_battery_driver_node_adc_single
                             PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
  target_link_libraries(${PROJECT_NAME}_test_battery_driver_node_adc_single
                        ${PROJECT_NAME}_common)
  target_link_libraries(${PROJECT_NAME}_test_battery_driver_node_adc_single
                        battery_parameters yaml-cpp)

  ament_add_gtest(
    ${PROJECT_NAME}_test_battery_driver_node_roboteq
    test/test_battery_driver_node_roboteq.cpp
    src/battery/adc_battery.cpp
    src/battery_driver_node.cpp
    src/battery_publisher/battery_publisher.cpp
    src/wireless_charger.cpp
    src/battery_publisher/dual_battery_publisher.cpp
    src/battery_publisher/single_battery_publisher.cpp
    src/battery/roboteq_battery.cpp
    src/protection/protection_publisher.cpp
    src/protection/uvp_detector.cpp
    src/protection/uvp_parameters.cpp)
  target_include_directories(${PROJECT_NAME}_test_battery_driver_node_roboteq
                             PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
  target_link_libraries(${PROJECT_NAME}_test_battery_driver_node_roboteq
                        ${PROJECT_NAME}_common)
  target_link_libraries(${PROJECT_NAME}_test_battery_driver_node_roboteq
                        battery_parameters yaml-cpp)

  ament_add_gtest(
    ${PROJECT_NAME}_test_uvp_detector test/protection/test_uvp_detector.cpp
    src/protection/uvp_detector.cpp)
  target_link_libraries(${PROJECT_NAME}_test_uvp_detector
                        ${PROJECT_NAME}_common)

  ament_add_gtest(
    ${PROJECT_NAME}_test_uvp_parameters test/protection/test_uvp_parameters.cpp
    src/protection/uvp_parameters.cpp)
  target_link_libraries(${PROJECT_NAME}_test_uvp_parameters
                        ${PROJECT_NAME}_common)
  target_link_libraries(${PROJECT_NAME}_test_uvp_parameters yaml-cpp)

  ament_add_gtest(
    ${PROJECT_NAME}_test_battery_driver_node_uvp
    test/test_battery_driver_node_uvp.cpp
    src/battery/adc_battery.cpp
    src/battery_driver_node.cpp
    src/battery_publisher/battery_publisher.cpp
    src/wireless_charger.cpp
    src/battery_publisher/dual_battery_publisher.cpp
    src/battery_publisher/single_battery_publisher.cpp
    src/battery/roboteq_battery.cpp
    src/protection/protection_publisher.cpp
    src/protection/uvp_detector.cpp
    src/protection/uvp_parameters.cpp)
  set_tests_properties(${PROJECT_NAME}_test_battery_driver_node_uvp
                       PROPERTIES TIMEOUT 180)
  target_include_directories(${PROJECT_NAME}_test_battery_driver_node_uvp
                             PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
  target_link_libraries(${PROJECT_NAME}_test_battery_driver_node_uvp
                        ${PROJECT_NAME}_common)
  target_link_libraries(${PROJECT_NAME}_test_battery_driver_node_uvp
                        battery_parameters yaml-cpp)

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
               "ROS_DOMAIN_ID=61;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
endif()

ament_export_dependencies(${PACKAGE_DEPENDENCIES})

ament_package()
