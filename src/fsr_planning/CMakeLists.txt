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
find_package(nav2_core REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)

include_directories(include)

add_library(dijkstra_planner SHARED src/dijkstra_planner.cpp)
target_include_directories(dijkstra_planner PUBLIC include)
ament_target_dependencies(dijkstra_planner
  nav2_core nav2_costmap_2d pluginlib rclcpp_lifecycle tf2_ros nav2_msgs)

if("$ENV{ROS_DISTRO}" STREQUAL "humble")
  target_compile_definitions(dijkstra_planner PUBLIC ROS_DISTRO_HUMBLE)
endif()

pluginlib_export_plugin_description_file(nav2_core global_planner_plugin.xml)

add_library(a_star_planner SHARED src/a_star_planner.cpp)
target_include_directories(a_star_planner PUBLIC include)
ament_target_dependencies(a_star_planner
  nav2_core nav2_costmap_2d pluginlib rclcpp_lifecycle tf2_ros nav2_msgs)

if("$ENV{ROS_DISTRO}" STREQUAL "humble")
  target_compile_definitions(a_star_planner PUBLIC ROS_DISTRO_HUMBLE)
endif()

install(
  DIRECTORY include
  DESTINATION include
)

install(TARGETS
  dijkstra_planner
  a_star_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(FILES global_planner_plugin.xml
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


ament_export_include_directories(include)
ament_export_dependencies(${dependencies})
ament_package()
