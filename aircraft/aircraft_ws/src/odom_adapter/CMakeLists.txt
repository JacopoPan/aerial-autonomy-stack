cmake_minimum_required(VERSION 3.8)
project(odom_adapter)

# ament dependencies
find_package(ament_cmake REQUIRED)

# ROS dependencies
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(odom_adapter src/odom_adapter_node.cpp)

ament_target_dependencies(odom_adapter rclcpp nav_msgs geometry_msgs sensor_msgs px4_msgs tf2_ros tf2_eigen)
target_link_libraries(odom_adapter Eigen3::Eigen)

install(TARGETS
  odom_adapter
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
