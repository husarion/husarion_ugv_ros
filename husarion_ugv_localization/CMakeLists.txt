cmake_minimum_required(VERSION 3.20)
project(husarion_ugv_localization)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

install(
  PROGRAMS scripts/nmea_socket_driver.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME nmea_socket_driver)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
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
