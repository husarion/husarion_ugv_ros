cmake_minimum_required(VERSION 3.22.1)
project(husarion_ugv_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(
    -Wall
    -Wextra
    -Wpedantic
    # -Werror cannot fix deprecated warnings in dependencies
    -Wsuggest-override
    -Wold-style-cast
    -Wno-array-bounds
    -pedantic-errors
    -Wshadow
    -Wswitch-enum
    -Wswitch-default)
endif()

set(PACKAGE_DEPENDENCIES
    ament_cmake
    gz-sim8
    gz-msgs10
    gz-plugin2
    gz-transport13
    rclcpp
    realtime_tools
    std_msgs
    std_srvs)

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
  INTERFACE rclcpp::rclcpp realtime_tools::realtime_tools ${std_msgs_TARGETS}
            ${std_srvs_TARGETS})

find_package(Qt5 REQUIRED COMPONENTS Core Quick QuickControls2)

add_library(EStopSystem SHARED src/estop_system.cpp)
target_link_libraries(EStopSystem ${PROJECT_NAME}_common)
target_link_libraries(EStopSystem gz-sim8 gz-plugin2)

set(CMAKE_AUTOMOC ON)
qt5_add_resources(resources_rcc src/gui/EStop.qrc)

add_library(EStop SHARED include/husarion_ugv_gazebo/gui/e_stop.hpp
                         src/gui/e_stop.cpp ${resources_rcc})
target_link_libraries(EStop ${PROJECT_NAME}_common)
target_link_libraries(
  EStop
  gz-sim8
  gz-plugin2
  ${Qt5Core_LIBRARIES}
  ${Qt5Qml_LIBRARIES}
  ${Qt5Quick_LIBRARIES}
  ${Qt5QuickControls2_LIBRARIES})

add_library(LEDStrip SHARED src/led_strip.cpp)
target_link_libraries(LEDStrip ${PROJECT_NAME}_common)
target_link_libraries(LEDStrip gz-sim8 gz-msgs10 gz-plugin2 gz-transport13)

install(
  TARGETS ${PROJECT_NAME}_common EStopSystem EStop LEDStrip
  EXPORT export_${PROJECT_NAME}
  RUNTIME DESTINATION bin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/setup_envs.sh.in")

ament_export_dependencies(${PACKAGE_DEPENDENCIES})
ament_export_include_directories(include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_package()
