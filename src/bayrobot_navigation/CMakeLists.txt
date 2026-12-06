cmake_minimum_required(VERSION 3.8)
project(bayrobot_navigation)

find_package(ament_cmake REQUIRED)

# No code to compile: just install the folders so ros2 launch can locate them
install(DIRECTORY config launch maps rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
