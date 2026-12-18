# fsr_planning

A ROS 2 C++ path-planning package providing grid-based global path planners (`Dijkstra` and `A*`) for the `fsr_one` robot.

## Overview

This package implements two standalone C++ ROS 2 planning nodes that compute collision-free paths using occupancy grid maps and TF2 transforms:

* **`dijkstra_planner`**: Computes shortest paths using Dijkstra's search algorithm.
* **`a_star_planner`**: Computes shortest paths using the A* heuristic search algorithm.

## Package Structure

```text
fsr_planning/
├── CMakeLists.txt
├── package.xml
├── README.md
├── include/
│   └── fsr_planning/
│       ├── a_star_planner.hpp
│       └── dijkstra_planner.hpp
└── src/
    ├── a_star_planner.cpp
    └── dijkstra_planner.cpp
```

## Dependencies

* `ament_cmake`
* `rclcpp`
* `nav_msgs`
* `geometry_msgs`
* `tf2_ros`

## Build

From the root of your ROS 2 workspace (`~/fsr_one`):

```bash
cd ~/fsr_one
colcon build --packages-select fsr_planning
source install/setup.bash
```

## Usage

### Run the Dijkstra Planner
```bash
ros2 run fsr_planning dijkstra_planner
```

### Run the A* Planner
```bash
ros2 run fsr_planning a_star_planner
```

## Quick Notes

* **Cleanup tip:** Your directory listing shows an extra empty `md` file (`~/fsr_one/src/fsr_planning/md`)—you can remove it with `rm ~/fsr_one/src/fsr_planning/md`.
* **Metadata:** Remember to update the `<description>`, `<maintainer>`, and `<license>` tags in `package.xml` before publishing.
