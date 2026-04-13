cmake_minimum_required(VERSION 3.8)
project(fairino_hardware_aarch64)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# Python package
ament_python_install_package(${PROJECT_NAME})

# Launch files
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

# Install python node as an executable
install(PROGRAMS
  ${PROJECT_NAME}/fr5_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
