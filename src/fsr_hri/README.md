# `fsr_hri` — Human-Robot Interaction (HRI) Web UI for FSR One

Standalone front-facing web interface and ROS 2 state manager for **Food Serving Robot v1 (`fsr_one`)**. Works offline on local robot Wi-Fi with zero external CDN dependencies and requires **no modifications** to existing `fsr_*` packages.

## Prerequisites

Install `rosbridge_suite` for your ROS 2 distro (e.g., `lyrical`):

```bash
sudo apt install ros-$ROS_DISTRO-rosbridge-suite
```

## Build & Run

```bash
cd /home/<your_dir>/Projects/fsr_one
colcon build --packages-select fsr_hri
source install/setup.bash

# Demo / HRI testing mode (simulates travel without Nav2):
ros2 launch fsr_hri hri.launch.py mock_nav:=true

# Real Nav2 mode (once navigate_to_pose action server is running):
ros2 launch fsr_hri hri.launch.py mock_nav:=false
```

## Web Views (default port `8080`)

| View | URL | Purpose |
| :--- | :--- | :--- |
| **Robot Face** | `http://<robot-ip>:8080/` | On-robot tablet display (expressions, motion gaze, obstacle alerts, touch-to-confirm) |
| **Customer App** | `http://<robot-ip>:8080/order.html` (or `?table=2`) | Mobile ordering, live per-order tracking, delivery confirmation |
| **Kitchen Board** | `http://<robot-ip>:8080/kitchen.html` | 4-column Kanban (Incoming / Preparing / Delivering / Delivered) + Dispatch & Recall |

## ROS 2 Topic Contract (`std_msgs/msg/String` JSON over `rosbridge_websocket` `:9090`)

- **Web → ROS:** `/fsr/order`, `/fsr/kitchen_cmd`, `/fsr/confirmed`
- **ROS → Web:** `/fsr/status` (`TRANSIENT_LOCAL`), `/fsr/orders_state` (`TRANSIENT_LOCAL`), `/fsr/motion_cue`
- **Read-only hooks into `fsr_one`:** `/safety_stop` (`std_msgs/Bool`), `/fsr_controller/odom` (`nav_msgs/Odometry`)

## Testing Obstacle Alerts Manually

While the robot is navigating, simulate a LiDAR obstacle block from another terminal:

```bash
ros2 topic pub --once /safety_stop std_msgs/msg/Bool "{data: true}"
# Resume:
ros2 topic pub --once /safety_stop std_msgs/msg/Bool "{data: false}"
```

