# Food Serving Robot v1

ROS 2 workspace for the Food Serving Robot v1, with packages for robot bringup, drive control, robot description and simulation, navigation, and the HRI web interface.

## Setup

Install ROS 2 and the dependencies required by the packages in `src/`. From the workspace root, install ROS dependencies, build, and source the workspace:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~/fsr_one
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

## Quick start

Launch the full simulated robot stack:

```bash
ros2 launch fsr_bringup simulated_fsr_bringup.launch.py
```

For the physical robot, use the hardware bringup only when the robot and its sensors are connected and ready:

```bash
ros2 launch fsr_bringup real_fsr_bringup.launch.py
```

## Package guides

- [Robot bringup](src/fsr_bringup/README.md) — simulated and physical robot launch instructions.
- [Controllers](src/fsr_controllers/README.md) — ros2_control, hardware interface, and keyboard teleoperation.
- [Robot description and simulation](src/fsr_description/README.md) — Xacro model, Gazebo worlds, and RViz.
- [HRI web interface](src/fsr_hri/README.md) — web UI setup, launch options, and ROS topic contract.
