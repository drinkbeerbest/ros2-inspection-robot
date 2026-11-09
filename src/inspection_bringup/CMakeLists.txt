cmake_minimum_required(VERSION 3.8)
project(inspection_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config worlds maps rviz models
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY tools
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
