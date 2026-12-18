# `fsr_bringup` — Robot Bringup

Launches the full robot stack in simulation or on the physical robot, including the robot description, controllers, localization, and teleoperation.

## Setup

From the workspace root, with your ROS 2 distribution sourced, install package dependencies and build:

```bash
cd ~/fsr_one
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

## Use

Start the simulated robot in the included warehouse world:

```bash
ros2 launch fsr_bringup simulated_fsr_bringup.launch.py
```

Start the physical robot with its IMU, RPLIDAR, and wheel hardware:

```bash
ros2 launch fsr_bringup real_fsr_bringup.launch.py
```

Only use the real-robot launch when the robot hardware is connected and ready. It defaults to real time and localization. To use SLAM instead of global localization:

```bash
ros2 launch fsr_bringup real_fsr_bringup.launch.py use_slam:=true
```

The simulation launch defaults to simulation time; the real-robot launch defaults to system time.
