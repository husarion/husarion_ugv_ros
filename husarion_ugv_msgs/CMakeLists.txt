cmake_minimum_required(VERSION 3.20)
project(husarion_ugv_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wold-style-cast)
endif()

option(HUSARION_WERROR "Treat compiler warnings as errors (CI)" OFF)
set(CMAKE_COMPILE_WARNING_AS_ERROR ${HUSARION_WERROR})

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(
  ${PROJECT_NAME}
  "msg/BatteryProtection.msg"
  "msg/ChargingStatus.msg"
  "msg/DriverState.msg"
  "msg/DriverStateNamed.msg"
  "msg/FaultFlag.msg"
  "msg/IOState.msg"
  "msg/LEDAnimation.msg"
  "msg/LEDAnimationQueue.msg"
  "msg/LEDImageAnimation.msg"
  "msg/LEDOutputState.msg"
  "msg/RobotDriverState.msg"
  "msg/RuntimeError.msg"
  "msg/ScriptFlag.msg"
  "msg/SystemStatus.msg"
  "srv/SetLEDAnimation.srv"
  "srv/SetLEDBrightness.srv"
  "srv/SetLEDImageAnimation.srv"
  DEPENDENCIES
  builtin_interfaces
  std_msgs)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
