cmake_minimum_required(VERSION 3.8)
project(fsr_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(include)

add_executable(
  dijkstra_planner
  src/dijkstra_planner.cpp
)

ament_target_dependencies(dijkstra_planner rclcpp nav_msgs geometry_msgs tf2_ros tf2_geometry_msgs)

add_executable(
  a_star_planner
  src/a_star_planner.cpp
)

ament_target_dependencies(a_star_planner rclcpp nav_msgs geometry_msgs tf2_ros tf2_geometry_msgs)

install(
  DIRECTORY include
  DESTINATION include
)

install(
  TARGETS dijkstra_planner a_star_planner
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


ament_export_include_directories(include)
ament_export_dependencies(${dependencies})
ament_package()
