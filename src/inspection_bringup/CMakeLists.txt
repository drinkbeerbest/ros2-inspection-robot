cmake_minimum_required(VERSION 3.8)
project(inspection_bringup)

find_package(ament_cmake REQUIRED)

find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

link_directories(${gazebo_dev_LIBRARY_DIRS})
add_library(inspection_visuals SHARED src/inspection_visuals.cpp)
target_compile_features(inspection_visuals PRIVATE cxx_std_17)
ament_target_dependencies(inspection_visuals gazebo_dev gazebo_ros rclcpp std_msgs)
install(TARGETS inspection_visuals LIBRARY DESTINATION lib)

install(DIRECTORY launch config worlds maps rviz models
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY tools
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
