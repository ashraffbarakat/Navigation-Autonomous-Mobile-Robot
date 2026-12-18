<div align="center">

# EDGES — Autonomous ROS 2 Navigation

**A differential-drive robot that localizes on a saved SLAM map, plans with Nav2, and drives a custom Gazebo maze — with a live Qt dashboard and a Turtlesim path replay.**

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![Nav2](https://img.shields.io/badge/Nav2-NavFn%20%2B%20MPPI-0A7BBB)
![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
![License](https://img.shields.io/badge/License-Apache--2.0-blue)

</div>

---

## Overview

EDGES drives through a custom Gazebo maze, localizes on a saved SLAM map with AMCL, and follows Nav2 goals set from RViz. A read-only desktop dashboard tracks the mission in real time. A separate odometry recorder saves the trajectory to CSV, and a feedback controller redraws it in Turtlesim.

### Features

- **One-command bring-up** — Gazebo, RViz, Nav2, dashboard and recorder start together with `complete_project.launch.py`.
- **Localization on a saved map** — AMCL on a pre-built SLAM Toolbox map; Nav2 starts only after a valid `map → base_footprint` transform.
- **Nav2 navigation** — NavFn global planner, MPPI controller, velocity smoother and collision monitor.
- **Custom RViz panel** — on-screen instructions and goal submission through the EDGES session node.
- **Live PyQt5 dashboard** — map, plan, travelled trail, accepted goal and rolling velocity plots, with CSV and PNG export.
- **Record and replay** — every run is logged to its own CSV and can be replayed in Turtlesim with pose feedback.
- **Safe lifecycle** — domain lock, publisher conflict check and clean shutdown on a single `Ctrl+C`.

## Preview

<div align="center">
  <img src="exports/20261218-020104-428448-map.png" alt="Dashboard map view" width="48%">
  <img src="exports/20261218-020104-528417-linear.png" alt="Linear velocity plot" width="48%">
</div>

## Quick Start

### Requirements

- Ubuntu 24.04
- ROS 2 Jazzy (desktop) with system Python 3.12
- Gazebo Harmonic via `ros_gz`
- A graphical session (RViz, Gazebo and Qt)

### Build

```bash
cd ~/modeling_ws
source /opt/ros/jazzy/setup.bash

sudo apt install python3-colcon-common-extensions python3-pyqt5 python3-pyqtgraph \
  python3-numpy python3-yaml ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-turtlesim ros-jazzy-rviz2

colcon build --symlink-install
source install/setup.bash
```

### Run

```bash
cd ~/modeling_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch edges_bringup complete_project.launch.py
```

1. **Wait for RViz.** When the map and the EDGES panel show *Set 2D Pose Estimate now at map (0, 0), pointing right*, continue.
2. **Set the initial pose.** Choose **2D Pose Estimate**, press at `(0, 0)`, drag right along +X and release. Check that the laser points line up with the walls. Nav2 starts automatically once localization is valid.
3. **Send a goal.** When you see *Nav2 ready. Use Nav2 Goal on the map.*, choose **Nav2 Goal**, press in free space and drag to set the heading.
   - Detour test: aim near `(2.0, 2.7)` m above the horizontal wall, dragging left.
   - Short first goal: `(1.24, 0)` facing right.
4. **Watch the dashboard.** Wait for `SUCCEEDED status=4 error_code=0` and zero velocity before sending another goal.
5. **Stop.** Press `Ctrl+C` **once** in the launch terminal and wait for the prompt. This closes the recording and stops the simulator.

### Launch arguments

| Argument | Default | Description |
| --- | --- | --- |
| `domain` | `66` | ROS domain ID (use `67` as an alternate) |
| `gazebo_gui` | `true` | Set `false` to hide Gazebo and keep RViz |
| `rviz` | `true` | Keep enabled for the manual steps |
| `dashboard` | `true` | Start the Qt dashboard |
| `record` | `true` | Record odometry to CSV |
| `record_dir` | `~/modeling_ws/recordings` | Output folder for recordings |
| `map` | `maps/maze_map.yaml` | Saved map used by the map server |

The launch uses local discovery, a fresh Gazebo partition per run, and locks the domain against a second unified launch. No manual exports are needed.

> **Note:** keep SLAM, teleop, docking and the standalone obstacle controller stopped during navigation.

## Recording and Replay

The recorder starts automatically and writes odometry at up to 10 Hz (simulation time). Each run creates a separate CSV, flushed row by row. Leave at least five simulation seconds before driving so the replay trim only removes startup.

To replay a run, copy the command printed after `Replay after Ctrl+C:` at startup. For example:

```bash
ros2 launch edges_bringup replay.launch.py domain:=66 \
  csv:="$HOME/modeling_ws/recordings/edges-20261218-153844-552270.csv"
```

The player discards rows with `elapsed_time < 5.0`, centres the path at `(5.5, 5.5)`, scales both axes by `min(5, 8 / max(width, height, 0.01))`, teleports pen-up, and waits five wall seconds before moving. Pose feedback steers the turtle through spaced waypoints and corrects the final yaw. The drawing stays open until `Ctrl+C`.

**CSV columns:** `timestamp`, `elapsed_time` (s), `x`, `y` (m), `yaw` (rad), `linear_velocity` (m/s), `angular_velocity` (rad/s). Restart the session after resetting the world; stale or repeated stamps are rejected.

## Architecture

```mermaid
flowchart LR
    G[Gazebo Harmonic · EDGES] <-->|ros_gz_bridge| R[ROS clock, scan, odom, TF, Twist]
    X[Xacro] --> P[robot_state_publisher] --> TF[TF tree]
    R --> TF
    R --> S[SLAM Toolbox during mapping]
    S --> M[PGM + YAML]
    M --> L[Map server + AMCL]
    R --> L
    L --> TF
    TF --> N[Nav2 · NavFn + MPPI]
    I[RViz 2D Pose Estimate] -->|initialpose| L
    A[RViz Nav2 Goal] -->|edges/rviz_goal| C[EDGES session]
    C -->|instructions| A
    C -->|NavigateToPose| N
    C -->|accepted UUID and target| D[PyQt5 dashboard]
    N -->|plan and action status| D
    TF --> D
    L --> D
    R --> D
    N --> V[Velocity smoother] --> B[Collision monitor] --> R
    R --> O[Odometry recorder] --> F[CSV] --> T[Replay] <-->|pose and Twist| U[Turtlesim]
```

## Repository Structure

| Path | Purpose |
| --- | --- |
| `src/edges_description/` | Xacro robot model, Gazebo plugins, `obstacle_world.sdf`, simulator launch, RViz assets |
| `src/edges_bringup/` | Maps, SLAM/Nav2 configs, RViz views, launch files, TF gate, session node, RViz goal panel |
| `src/obstacle_avoidance_controller/` | Legacy standalone reactive driving demo (keep stopped during Nav2) |
| `src/path_recorder/` | Timer-driven `path_to_csv_recorder` |
| `src/turtlesim_replay/` | `turtlesim_player` and path comparison |
| `src/navigation_dashboard/` | Qt dashboard, ROS subscriptions, controls and exports |
| `recordings/`, `exports/` | Recorded runs, dashboard CSVs and plot images |
| `path.csv`, `mission.csv` | Preserved original and earlier three-goal recordings |
| `tools/` | Verification and audit scripts |

## Dashboard

The Qt thread polls ROS without blocking and refreshes at a nominal 10 Hz. Plot time and action elapsed time use ROS simulation seconds. Stale command and odometry values appear as gaps after two seconds; the last map stays visible offline.

- **Map view:** wheel to zoom, drag to pan, **Fit map** to reset. Green = robot base (line points forward), blue = current plan, pink = travelled path, gold = accepted goal.
- **Plots:** **Pause plots** freezes the rolling plots; set a 5–600 s window; **Clear history** resets plots, distance and trail without deleting files.
- **Export:** **Start/Stop capture** writes a timestamped dashboard CSV, **Export CSV** saves displayed history, **Save images** writes four PNGs. Default folder: `./exports`.
- **Remapping:** ROS parameters `odom_topic`, `cmd_vel_topic`, `map_topic`, `plan_topic`, `status_topic`, `goal_topic`, `map_frame`, `base_frame`, `export_dir`. Example: `--ros-args -p cmd_vel_topic:=/cmd_vel_smoothed`.
- The dashboard is **read-only** and cannot send goals.

## ROS Interfaces

| Topic / Action | Type | Role |
| --- | --- | --- |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulation clock |
| `/scan` | `sensor_msgs/msg/LaserScan` | 360 rays, `lidar_link`, 10 Hz |
| `/odom` | `nav_msgs/msg/Odometry` | DiffDrive pose and twist, 30 Hz |
| `/joint_states` | `sensor_msgs/msg/JointState` | Wheel joints |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | Dynamic and fixed transforms |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Map server or SLAM |
| `/amcl_pose`, `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Localization estimate and RViz initialization |
| `/plan`, `/local_plan` | `nav_msgs/msg/Path` | Global route and local trajectory |
| `/cmd_vel_nav` → `/cmd_vel_smoothed` → `/cmd_vel` | `geometry_msgs/msg/Twist` | Controller → smoother → collision monitor → Gazebo |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Mission request and result |
| `/edges/rviz_goal` | `geometry_msgs/msg/PoseStamped` | RViz panel → session |
| `/edges/instructions` | `std_msgs/msg/String` | Prompts and goal results for RViz |
| `/edges/accepted_goal` | `std_msgs/msg/String` | JSON: `uuid`, `frame`, `x`, `y`, `yaw` |
| `/turtle1/pose`, `/turtle1/cmd_vel` | `turtlesim/msg/Pose`, `Twist` | Replay feedback and control |

### TF tree

```text
map
└── odom                          AMCL or SLAM Toolbox
    └── base_footprint            Gazebo DiffDrive via bridge
        └── base_link             robot_state_publisher (fixed)
            ├── lidar_link        fixed
            ├── caster_link       fixed
            ├── continuous_link   left wheel
            └── continuous_link_2 right wheel
```

### Robot model

5 kg body, 0.70 × 0.50 × 0.30 m; wheels 0.10 m radius, 0.08 m wide, 0.50 m separation. Costmap footprint is x ±0.35 m, y ±0.29 m plus 0.02 m padding. The drive axle sits 0.175 m behind the original footprint origin, so DiffDrive odometry is approximate when turning about that axle; AMCL corrects drift in map coordinates.

## Testing and Verification

```bash
colcon build --symlink-install
colcon test
colcon test-result --verbose
```

| Check | Result |
| --- | --- |
| Build and tests | 6 packages built. 15 tests: 11 passed, 4 copyright checks skipped, 0 failures |
| Simulation and TF | One Gazebo server, one clock bridge, no backward clock jumps in 1,754 samples, 24 scans × 360 rays, one TF writer per child |
| RViz mission | Both Nav2 lifecycle managers activated in sequence. Robot detoured around the wall to ≈ (2.01, 2.72) — `status=4`, `error=0` |
| Record and replay | 440 rows, 43.90 s, 5.363 m. 390 retained, 91 waypoints, 2,075 turtle poses in 33.20 s, RMS path error 0.00066, endpoint error 0.07093 turtle units |
| Trim check | 469-row recording: 50 rows skipped (< 5 s), 419 retained, 2,163 poses in 34.75 s |
| Shutdown and restart | All 25 tracked processes exited cleanly; restart used a fresh partition and a single clock |

## Known Limitations

- Simulation can run slower than wall time; each final motion run logged one missed 10 Hz control cycle. Trials cover the supplied maze and selected goals only.
- RViz may log a GLSL sampler error on some machines; the map, scan, robot and route remain visible. Transient missing-transform warnings are normal before AMCL accepts the initial pose.
- The idle Nav2 docking server also advertises `/cmd_vel` — avoid competing motion commands. If bring-up waits at localization, make sure the simulation is playing and repeat the pose estimate at the robot's actual position.
- Replay measures scaled odometry geometry only. It skips intermediate pauses and in-place turns and does not reproduce timing. RMS error is distance to the reference polyline and cannot confirm temporal correspondence at crossings.
- Mapping evidence covers a partial SLAM grid; the demo uses the supplied saved map and no new full survey was conducted.

## Contributing

Issues and pull requests are welcome. Please run `colcon build` and `colcon test` before submitting, and keep changes limited to one concern per PR.

## License

Released under the **Apache-2.0** license. See [`LICENSE`](LICENSE) for details.

## Author

**Ashraf Barakat** — [GitHub](https://github.com/) · ashrafbarakat@yahoo.com
