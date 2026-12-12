cmake_minimum_required(VERSION 3.8)
project(offboard_control)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(px4_ros2_cpp REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(autopilot_interface_msgs REQUIRED)
find_package(geographic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ground_system_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

# Prefer GeographicLib's CMake config, fall back to Debian's Find module
find_package(GeographicLib CONFIG QUIET)
if(NOT GeographicLib_FOUND)
  list(APPEND CMAKE_MODULE_PATH "/usr/share/cmake/geographiclib")
  find_package(GeographicLib MODULE REQUIRED)
endif()
include_directories(../autopilot_interface/src) # betaflight_stick_constants.hpp, shared with betaflight_interface

add_executable(px4_offboard src/px4_offboard.cpp)
target_link_libraries(px4_offboard ${GeographicLib_LIBRARIES})
ament_target_dependencies(px4_offboard 
                          rclcpp
                          rclcpp_action
                          px4_msgs
                          px4_ros2_cpp
                          geometry_msgs
                          autopilot_interface_msgs
                          std_msgs
                          nav_msgs
                          ground_system_msgs
                          vision_msgs
                          )

add_executable(ardupilot_guided src/ardupilot_guided.cpp)
target_link_libraries(ardupilot_guided ${GeographicLib_LIBRARIES})
ament_target_dependencies(ardupilot_guided
                          rclcpp
                          rclcpp_action
                          mavros_msgs
                          geometry_msgs
                          nav_msgs
                          sensor_msgs
                          autopilot_interface_msgs
                          geographic_msgs
                          std_msgs
                          ground_system_msgs
                          vision_msgs
                          )

add_executable(betaflight_rc_override src/betaflight_rc_override.cpp)
target_link_libraries(betaflight_rc_override ${GeographicLib_LIBRARIES})
ament_target_dependencies(betaflight_rc_override
                          rclcpp
                          geometry_msgs
                          nav_msgs
                          sensor_msgs
                          autopilot_interface_msgs
                          ground_system_msgs
                          vision_msgs
                          )

install(TARGETS
  px4_offboard
  ardupilot_guided
  betaflight_rc_override
  DESTINATION lib/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
