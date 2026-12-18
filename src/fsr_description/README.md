# `fsr_description` — Robot Model and Simulation

Provides the FSR One Xacro/URDF model, RViz configuration, Gazebo worlds, and Gazebo launch file.

## Setup

Install ROS 2 dependencies for the workspace and build the description together with its controller package. Gazebo simulation requires compatible Gazebo Sim and ROS-Gazebo packages, including `ros_gz_sim` and `ros_gz_bridge`.
Make sure `ros_gz_bridge` is installed for your ROS 2 distribution; it is used by the Gazebo launch.

```bash
cd ~/fsr_one
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select fsr_description fsr_controllers
source install/setup.bash
```

## Use

Launch the robot in Gazebo (the default world is `empty`):

```bash
ros2 launch fsr_description gazebo.launch.py
```

Select one of the included worlds with `world_name`:

```bash
ros2 launch fsr_description gazebo.launch.py world_name:=small_warehouse
ros2 launch fsr_description gazebo.launch.py world_name:=no_roof_small_warehouse
```

The `world_name` value is the world filename without its `.world` extension. The launch file also accepts:

| Argument | Default | Description |
| :--- | :--- | :--- |
| `model` | `fsr_description/urdf/fsr_one.xacro` | Path to the robot Xacro model. |
| `use_sim_time` | `True` | Use Gazebo simulation time. |

To inspect the robot model in RViz with a joint-state GUI instead:

```bash
ros2 launch fsr_description display.launch.py
```
