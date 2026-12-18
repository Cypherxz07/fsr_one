cmake_minimum_required(VERSION 3.10)
project(fsr_hri)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  ${PROJECT_NAME}/hri_manager.py
  ${PROJECT_NAME}/web_server.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config web
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
