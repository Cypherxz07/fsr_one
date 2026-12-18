# `fsr_motion_planner` — Path-Following Controllers for FSR One

Custom path-tracking controllers for **Food Serving Robot v1 (`fsr_one`)**. They take a global path from `fsr_planning` (A\* or Dijkstra on the saved map) and turn it into velocity commands on `/cmd_vel`. This package does **not** use Nav2.

Two controllers are provided as separate executables:

| Executable | Algorithm | Behaviour |
| :--- | :--- | :--- |
| `pd_motion_planner` | PD controller on distance and heading error to a point `step_size` ahead on the path | Slows down near the target and when heading error is large |
| `pure_pursuit` | Pure pursuit on a look-ahead "carrot" point | Constant forward speed, angular velocity from path curvature |

## How It Fits Together

```
/goal_pose ──► fsr_planning (a_star_planner) ──► /a_star/path ──► fsr_motion_planner ──► /cmd_vel ──► twist_mux ──► robot
                     ▲                                                    ▲
                   /map (fsr_mapping / map_server)           TF: odom → base_footprint (fsr_localization)
```

## Prerequisites

- `fsr_localization` running (provides the `odom` → `base_footprint` and `map` → `odom` TF)
- A map on `/map` (`map_server` or `slam_toolbox`)
- `fsr_planning` running to produce the path

## Build & Run

```bash
cd /home/<username>/fsr_one
colcon build --packages-select fsr_planning fsr_motion_planner
source install/setup.bash

# 1. Robot bringup (sensors, controllers, localization)
ros2 launch fsr_bringup simulated_fsr_bringup.launch.py      # or real_fsr_bringup.launch.py

# 2. Global planner
ros2 run fsr_planning a_star_planner

# 3. Controller (pick one)
ros2 run fsr_motion_planner pd_motion_planner
ros2 run fsr_motion_planner pure_pursuit
```

Send a goal with **2D Goal Pose** in RViz, or:

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
"{header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}"
```

Set parameters from the command line:

```bash
ros2 run fsr_motion_planner pd_motion_planner --ros-args \
  -p max_linear_velocity:=0.2 -p goal_tolerance:=0.15

# Follow the Dijkstra planner's path instead of A*:
ros2 run fsr_motion_planner pd_motion_planner --ros-args -p path_topic:=/dijkstra/path
```

RViz config: `rviz/motion_planning.rviz` (shows `/a_star/path`, the visited map, `/map`, `/scan` and `/particle_cloud`).

## Parameters

**Common (both controllers)**

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `path_topic` | `/a_star/path` | Path to follow |
| `odom_frame` | `odom` | Frame the plan is transformed into |
| `base_frame` | `base_footprint` | Robot frame |
| `max_linear_velocity` | `0.3` | m/s |
| `max_angular_velocity` | `1.0` | rad/s |
| `goal_tolerance` | `0.1` | Distance to the final pose (m) at which the goal counts as reached |

**`pd_motion_planner` only**

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `kp_linear`, `kd_linear` | `2.0`, `0.1` | Distance PD gains |
| `kp_angular`, `kd_angular` | `2.0`, `0.1` | Heading PD gains |
| `step_size` | `0.2` | Distance ahead along the path to aim at (m) |

**`pure_pursuit`:** the look-ahead distance is fixed at `0.2` m in code (not yet a parameter).

## Inputs / Outputs

| Direction | Topic / Frame | Type | Notes |
| :--- | :--- | :--- | :--- |
| In | `/a_star/path` (configurable) | `nav_msgs/Path` | New path replaces the current one |
| In | TF `odom` → `base_footprint`, `map` → `odom` | TF | Plan is transformed into `odom` |
| Out | `/cmd_vel` | `geometry_msgs/Twist` | Goes through `twist_mux` (priority 10, keyboard teleop has priority 99) |
| Out | `/pd/next_pose` | `geometry_msgs/PoseStamped` | PD target pose (debug) |
| Out | `/pure_pursuit/carrot` | `geometry_msgs/PoseStamped` | Pure-pursuit carrot (debug) |

The control loop runs at 10 Hz. When the robot is within `goal_tolerance` of the last path pose, it publishes zero velocity, logs `Goal Reached` and clears the path.

## Safety Notes

- Keep speeds low when carrying food. Both controllers default to 0.3 m/s.
- Keyboard teleop overrides navigation through `twist_mux`, so you can take over at any time.
- These controllers follow the global path only. There is no local obstacle avoidance and no `/safety_stop` handling yet, so only run them in a mapped, obstacle-free area.
- Test new gains and speeds in simulation or an open space first.

## Troubleshooting

- **Robot does not move:** check that a path is published (`ros2 topic echo /a_star/path --once`), that `/cmd_vel` is being published, and that `twist_mux` is running.
- **"Could not transform" warnings:** the TF tree is incomplete. Check `fsr_localization` (`odom` → `base_footprint` and `map` → `odom`).
- **Robot oscillates:** lower `kp_angular` or raise `kd_angular` (PD), or reduce `max_angular_velocity`.
- **Robot cuts corners:** reduce `step_size`, or lower the speed.