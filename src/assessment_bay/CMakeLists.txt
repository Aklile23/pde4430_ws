cmake_minimum_required(VERSION 3.8)
project(assessment_bay)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds launch
  DESTINATION share/${PROJECT_NAME}/
)

# Nodes, plus the shared geometry module they import
install(PROGRAMS
  scripts/spawn_objects.py
  scripts/bay_checker.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES
  scripts/bay_layout.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
