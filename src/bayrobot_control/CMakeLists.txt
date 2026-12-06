cmake_minimum_required(VERSION 3.8)
project(bayrobot_control)

find_package(ament_cmake REQUIRED)

# No code to compile: install the controller configuration so $(find bayrobot_control) works
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
