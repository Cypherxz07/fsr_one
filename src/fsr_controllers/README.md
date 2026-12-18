# `fsr_controllers` — Robot Controllers

Contains the robot's `ros2_control` hardware interface, differential-drive controller configuration, and velocity-command mux and relay used for keyboard teleoperation.

## Setup

From the workspace root, with your ROS 2 distribution sourced:

```bash
cd ~/fsr_one
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to fsr_controllers
source install/setup.bash
```

## Use

For physical hardware, start the controller manager, robot state publisher, and controller spawners:

```bash
ros2 launch fsr_controllers hardware_interface.launch.py
```

This selects the physical hardware plugin. The serial-device path is configured in `ros2_control/fsr_one.ros2_control.xacro` and must match the connected robot.

In another terminal, launch the keyboard teleop, velocity mux, and relay:

```bash
ros2 launch fsr_controllers twist_mux_control.launch.py use_sim_time:=false
```

The launch opens a keyboard teleop terminal. The mux arbitrates keyboard commands on `/input_key/cmd_vel` and navigation commands on `/cmd_vel`; keyboard input has the higher configured priority.

`fsr_control.launch.py` is also available to start the controller manager, robot state publisher, controller spawners, and RViz. Ensure the robot description's selected control plugin matches the hardware or simulator before using it.
