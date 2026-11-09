cmake_minimum_required(VERSION 3.8)
project(inspection_state)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(inspection_interfaces REQUIRED)

add_executable(task_state_node src/task_state_node.cpp)
ament_target_dependencies(task_state_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  inspection_interfaces
)

install(TARGETS task_state_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
