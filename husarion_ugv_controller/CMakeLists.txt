cmake_minimum_required(VERSION 3.20)
project(husarion_ugv_controller)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

# The test loads the hardware controller launch, so it needs the hardware
# packages installed.
if(BUILD_TESTING AND "$ENV{HUSARION_ROS_BUILD_TYPE}" STREQUAL "hardware")
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(${PROJECT_NAME}_test_controller_launch
                        test/test_controller_launch.py TIMEOUT 120)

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
               "ROS_DOMAIN_ID=63;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
endif()

ament_package()
