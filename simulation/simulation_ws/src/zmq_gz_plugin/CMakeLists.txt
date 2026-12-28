cmake_minimum_required(VERSION 3.8)
project(zmq_gz_plugin)

add_compile_options(-O3)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)

# Find Gazebo Dependencies
find_package(gz-sim8 REQUIRED)

# Find ZeroMQ via PkgConfig
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED libzmq)

add_library(zmq_gz_plugin SHARED src/zmq_gz_plugin.cpp)

# Manually link non-ROS system libraries (Gazebo & ZMQ)
target_link_libraries(zmq_gz_plugin
  gz-sim8::gz-sim8
  ${ZMQ_LIBRARIES}
)

# Add ZMQ include directories explicitly
target_include_directories(zmq_gz_plugin PUBLIC
  ${ZMQ_INCLUDE_DIRS}
)

install(TARGETS zmq_gz_plugin
  DESTINATION lib)

ament_package()
