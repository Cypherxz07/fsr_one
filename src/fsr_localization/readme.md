# `fsr_localization` — Odometry Fusion & Map Localization for FSR One

Two-stage localization for **Food Serving Robot v1 (`fsr_one`)**:

1. **Local localization:** an EKF (`robot_localization`) fuses wheel odometry and IMU yaw rate to produce a smooth `odom` → `base_footprint` transform.
2. **Global localization:** `nav2_map_server` + AMCL localize the robot on a saved map and publish `map` → `odom`.

## Prerequisites

```bash
sudo apt install ros-$ROS_DISTRO-robot-localization ros-$ROS_DISTRO-nav2-amcl \
                 ros-$ROS_DISTRO-nav2-map-server ros-$ROS_DISTRO-nav2-lifecycle-manager
```

A saved map from `fsr_mapping` is required for global localization.

## Build & Run

```bash
cd /home/<username>/fsr_one
colcon build --packages-select fsr_localization fsr_mapping
source install/setup.bash

# Local localization (EKF) — real robot:
ros2 launch fsr_localization local_localization.launch.py use_sim_time:=false

# Global localization (map_server + AMCL) on a chosen map:
ros2 launch fsr_localization global_localization.launch.py map_name:=mte_lab use_sim_time:=false
```

Both launch files are also started by `fsr_bringup` (EKF after 5 s, AMCL after 8 s), so normally you only need:

```bash
ros2 launch fsr_bringup real_fsr_bringup.launch.py
ros2 launch fsr_bringup simulated_fsr_bringup.launch.py
```

> Defaults differ: `local_localization.launch.py` uses `use_sim_time:=false`, while `global_localization.launch.py` defaults to `true` (with map `no_roof_small_warehouse`). Set it explicitly on the real robot.

## Launch Arguments

| Launch file | Argument | Default | Purpose |
| :--- | :--- | :--- | :--- |
| `global_localization` | `map_name` | `no_roof_small_warehouse` | Folder under `fsr_mapping/maps/` |
| `global_localization` | `amcl_config` | `config/amcl.yaml` | AMCL parameter file |
| both | `use_sim_time` | `true` (global) / `false` (local) | Use `/clock` |

## Setting the Initial Pose

AMCL starts at `(0, 0, yaw 0)` (`set_initial_pose: true`). If the robot starts elsewhere, use **2D Pose Estimate** in RViz or publish:

```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: 'map'}, pose: {pose: {position: {x: 1.0, y: 2.0}, orientation: {w: 1.0}}}}"
```

## Inputs / Outputs

| Direction | Topic / Frame | Type | Notes |
| :--- | :--- | :--- | :--- |
| In | `/fsr_controller/odom` | `nav_msgs/Odometry` | Wheel odometry (EKF uses forward velocity only) |
| In | `/imu/out` | `sensor_msgs/Imu` | IMU (EKF uses yaw rate only) |
| In | `/scan` | `sensor_msgs/LaserScan` | AMCL scan input |
| In | `/map` | `nav_msgs/OccupancyGrid` | From `map_server` |
| In | `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | Initial pose estimate |
| Out | TF `odom` → `base_footprint` | TF | Published by the EKF (`ekf_filter_node`) |
| Out | TF `map` → `odom` | TF | Published by AMCL |
| Out | `/amcl_pose`, `/particle_cloud` | pose / particles | AMCL estimate |
| Out | `/imu/data` | `sensor_msgs/Imu` | Simulation only: `/imu/out` with covariances added |

## Nodes & Scripts

| Node / Script | Purpose |
| :--- | :--- |
| `ekf_filter_node` | EKF at 30 Hz, 2D mode, world frame `odom` |
| `map_server`, `amcl`, `lifecycle_manager_localization` | Global localization (autostart) |
| `imu_covariance.py` | Adds covariance to `/imu/out` and republishes on `/imu/data`. Started only when `use_sim_time:=true` |
| `imu_republisher.py` | Republishes `/imu/out` as `/imu_ekf` with frame `base_footprint_ekf`. Not installed or launched by default |

## Configuration

- `config/ekf.yaml`: frames (`odom`, `base_footprint`), fused inputs and noise covariances. Wheel odometry contributes forward velocity and the IMU contributes yaw rate.
- `config/amcl.yaml`: `DifferentialMotionModel`, `likelihood_field` laser model, 500–2000 particles, update thresholds `update_min_d: 0.25` m and `update_min_a: 0.2` rad, `base_frame_id: base_footprint`.

## Verifying Localization

```bash
ros2 run tf2_ros tf2_echo map base_footprint
ros2 topic echo /amcl_pose --once
```

In RViz, the live scan should line up with the map walls. If it does not, re-set the initial pose and drive a short distance so the particles converge.

## Troubleshooting

- **"Message Filter dropping message" warnings:** the TF tree is incomplete. Check that the EKF is running (`odom` → `base_footprint`) and that `use_sim_time` matches on all nodes.
- **Map fails to load:** `global_localization` expects `fsr_mapping/maps/<map_name>/map.yaml`. Check that `map_name` matches a folder, that the map was installed (rebuild `fsr_mapping`), and that the `image:` entry in `map.yaml` matches the real image filename.
- **Robot pose jumps:** set the initial pose again, or raise `min_particles` / `max_particles`.
- **Heading drifts:** check the `/imu/out` data and the EKF covariances.