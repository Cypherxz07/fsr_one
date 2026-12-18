# `fsr_mapping` — SLAM Mapping & Map Storage for FSR One

Builds 2D occupancy-grid maps for **Food Serving Robot v1 (`fsr_one`)** using `slam_toolbox` (synchronous mode) and the RPLidar A1 scan. The package also stores the saved maps that `fsr_localization` loads at runtime.

## Prerequisites

```bash
sudo apt install ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-nav2-map-server \
                 ros-$ROS_DISTRO-nav2-lifecycle-manager
```

## Build & Run

```bash
cd /home/<username>/fsr_one
colcon build --packages-select fsr_mapping
source install/setup.bash

# Standalone (robot bringup/sensors must already be running):
ros2 launch fsr_mapping slam.launch.py use_sim_time:=false

# Via full bringup (recommended):
ros2 launch fsr_bringup real_fsr_bringup.launch.py use_slam:=true            # real robot
ros2 launch fsr_bringup simulated_fsr_bringup.launch.py use_slam:=true       # Gazebo
```

> `use_sim_time` defaults to `true` in `slam.launch.py`. Pass `use_sim_time:=false` on the real robot when launching it standalone.

Drive the robot slowly around the whole area using keyboard teleop (via `twist_mux`, topic `/input_key/cmd_vel`) and close loops where possible:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/input_key/cmd_vel
```

## Saving a Map

```bash
mkdir -p ~/fsr_one/src/fsr_mapping/maps/<map_name>
ros2 run nav2_map_server map_saver_cli -f ~/fsr_one/src/fsr_mapping/maps/<map_name>/map
```

Maps must be saved as `maps/<map_name>/map.yaml` + `map.pgm`, because `fsr_localization` builds the path as `maps/<map_name>/map.yaml`. Rebuild afterwards so the map is installed (`colcon build --packages-select fsr_mapping`).

## Included Maps

| Map name | Resolution | Notes |
| :--- | :--- | :--- |
| `no_roof_small_warehouse` | 0.02 m | Default map for the Gazebo simulation |
| `small_warehouse` | 0.05 m | Uses `map_rotated.png` |
| `mte_lab` | 0.05 m | Real-world lab map |

## Nodes Launched

| Node | Package / Executable | Purpose |
| :--- | :--- | :--- |
| `slam_toolbox` | `slam_toolbox` / `sync_slam_toolbox_node` | Builds the map and publishes `map` → `odom` |
| `map_saver_server` | `nav2_map_server` / `map_saver_server` | Map saving (lifecycle node) |
| `lifecycle_manager` | `nav2_lifecycle_manager` | Manages `map_saver_server` |

## Inputs / Outputs

| Direction | Topic / Frame | Type | Notes |
| :--- | :--- | :--- | :--- |
| In | `/scan` | `sensor_msgs/LaserScan` | RPLidar A1 (frame `laser_frame`) |
| In | TF `odom` → `base_footprint` | TF | From the EKF in `fsr_localization` |
| Out | `/map` | `nav_msgs/OccupancyGrid` | Live map |
| Out | TF `map` → `odom` | TF | Published by `slam_toolbox` |

## Configuration

`config/slam_toolbox.yaml` (override with `slam_config:=/path/to/file.yaml`):

| Parameter | Value | Meaning |
| :--- | :--- | :--- |
| `mode` | `mapping` | Switch to `localization` to localize with slam_toolbox |
| `base_frame` / `odom_frame` / `map_frame` | `base_footprint` / `odom` / `map` | TF frames |
| `resolution` | `0.05` | Metres per cell |
| `min_laser_range` / `max_laser_range` | `0.3` / `12.0` | Scan range limits (m) |
| `minimum_travel_distance` / `minimum_travel_heading` | `0.5` / `0.5` | Motion needed before a new scan is processed |
| `map_update_interval` | `5.0` | Seconds between map publishes |
| `do_loop_closing` | `true` | Loop closure enabled |

## Troubleshooting

- **No map appears:** check `/scan` is publishing and that `odom` → `base_footprint` exists (`ros2 run tf2_tools view_frames`). Start `fsr_localization`'s `local_localization.launch.py` first, since it provides the EKF odometry TF.
- **Map smears or drifts:** drive slower and make sure the wheel odometry and IMU are calibrated.
- **Walls appear doubled:** the `laser_frame` transform in the URDF is probably wrong.
- **Do not run SLAM and global localization together.** Both publish `map` → `odom`. `fsr_bringup` handles this with the `use_slam` flag.