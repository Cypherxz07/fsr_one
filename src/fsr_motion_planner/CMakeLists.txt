cmake_minimum_required(VERSION 3.8)
project(fsr_motion_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)


include_directories(include)

add_executable(
  pd_motion_planner
  src/pd_motion_planner.cpp
)

add_executable(
  pure_pursuit
  src/pure_pursuit.cpp
)

ament_target_dependencies(pd_motion_planner rclcpp nav_msgs geometry_msgs tf2_ros tf2_geometry_msgs)
ament_target_dependencies(pure_pursuit rclcpp nav_msgs geometry_msgs tf2_ros tf2_geometry_msgs)

install(
  DIRECTORY include
  DESTINATION include
)

install(
  TARGETS pd_motion_planner pure_pursuit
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
