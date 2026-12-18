**EDGES -  ROS 2 navigation**  
   
 EDGES drives through a custom Gazebo maze, localizes on a saved SLAM map, and follows Nav2 goals. A read-only desktop dashboard tracks the mission. A separate odometry recorder produces a trajectory that a feedback controller draws in Turtlesim.  
   
 **Demonstration**  
   
 In a fresh Bash terminal on the built machine, prepare the environment once.  
```  
cd ~/modeling_ws    
  source /opt/ros/jazzy/setup.bash    
  source install/setup.bash    
      
   
```  
**Start the entire project with one command.**  
```  
ros2 launch edges_bringup complete_project.launch.py    
      
   
```  
1. Leave Gazebo running. In RViz, wait for the map and the EDGES panel or terminal message **Set 2D Pose Estimate now at map (0, 0), pointing right. Wait for Nav2.**  
2. Select **2D Pose Estimate**. At the spawn in the centre of the map, press at (0, 0), drag horizontally right along +X and release. Check that the laser points align with the walls. The unified launch waits for a running clock and a fresh transform from map to base_footprint. It starts the navigation servers automatically after localization.  
3. Wait for **Nav2 ready. Use Nav2 Goal on the map.** Select **Nav2 Goal**, press in free space and drag to set the final heading. For the tested detour from spawn, aim near (2.0, 2.7) m above the horizontal wall and drag left. Watch the plan go around its right end. For a shorter first goal, try (1.24, 0) facing right.  
4. Watch the dashboard's blue plan, pink trail and velocity plots. Wait for **SUCCEEDED status=4 error_code=0** and zero velocity before sending another goal or stopping.  
5. Press **Ctrl+C once** in the launch terminal and wait for the prompt. This closes the recording and stops the simulator. To restart, repeat the launch command and set the pose again.  
   
 The default launch uses local discovery on ROS domain 66 and a fresh Gazebo partition on each run. It checks for conflicting publishers and locks the domain against another unified launch. No exports are needed. Use `domain:=67` for an unused alternate domain or `gazebo_gui:=false` to hide Gazebo while keeping RViz. Other arguments include `map`, `record_dir`, `record`, `rviz` and `dashboard`. Keep RViz enabled for the manual steps. Leave SLAM, teleop, docking and the standalone obstacle controller stopped during navigation.  
 **Recording and replay**  
   
 The recorder starts automatically and writes fresh odometry at up to 10 Hz in simulation time. Each run creates a separate CSV file. Rows are flushed as they arrive. Leave at least five simulation seconds before driving so the replay trim only removes startup. The dashboard's optional capture is separate.  
 **To replay the same run**, copy the command printed after `Replay after Ctrl+C:` at startup and execute it in the same terminal once shutdown finishes. It contains the exact filename. For example, this is the verified RViz detour.  
```  
ros2 launch edges_bringup replay.launch.py domain:=66 csv:="$HOME/modeling_ws/recordings/edges-20261218-153844-552270.csv"    
      
   
```  
To reproduce the original 469-sample check, use this recording.  
```  
ros2 launch edges_bringup replay.launch.py domain:=66 csv:="$HOME/modeling_ws/recordings/edges-20261218-015815-835230.csv"    
      
   
```  
The launch opens a fresh Turtlesim. The player discards rows with `elapsed_time < 5.0` and keeps the boundary at 5.00 s. It centres the retained path at (5.5, 5.5), scales both axes by `min(5, 8 / max(width, height, 0.01))`, teleports pen-up and waits **another five wall seconds** before moving. Pose feedback guides the turtle through spaced waypoints and corrects final yaw. After completion the drawing stays open until **Ctrl+C**.  
   
 CSV fields are `timestamp` and `elapsed_time` in seconds, odometry `x` and `y` in metres, `yaw` in radians, `linear_velocity` in m/s and `angular_velocity` in rad/s. Restart the session after resetting the world. Stale or repeated stamps are rejected.  
   
   
 **Architecture**  
```  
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
  
|  |  |  
| - | - |  
|   |    |  
| **Location** |  **Purpose** |  
| `src/edges_description/` |  Xacro robot, Gazebo plugins, obstacle_world.sdf, simulator launch and original RViz assets |  
| `src/edges_bringup/` |  Installed maps, SLAM/Nav2 configs, RViz view, launch files, TF gate, session, RViz panel and existing position/velocity utility |  
| `src/obstacle_avoidance_controller/` |  Legacy standalone reactive driving demo. Keep it and both autonomous_robot launches stopped during Nav2. |  
| `src/path_recorder/` |  Timer-driven path_to_csv_recorder |  
| `src/turtlesim_replay/` |  turtlesim_player and path comparison |  
| `src/navigation_dashboard/` |  dashboard, ROS subscriptions, Qt controls and exports |  
| `path.csv`, `mission.csv` |  Preserved original and earlier three-goal recordings |  
| `tools/`, `evidence/` |  Verification scripts, logs, screenshots, measured data and exports |  
  
   
   
   
 **Build**  
   
 Use Ubuntu 24.04, ROS 2 Jazzy desktop with system Python 3.12, Gazebo Harmonic via ros_gz, and a graphical session for Qt. Install missing dependencies as needed.  
```  
cd ~/modeling_ws    
  source /opt/ros/jazzy/setup.bash    
  sudo apt install python3-colcon-common-extensions python3-pyqt5 python3-pyqtgraph python3-numpy python3-yaml ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-turtlesim ros-jazzy-rviz2    
  colcon build --symlink-install    
  source install/setup.bash    
     
```  
**Dashboard**  
   
 The Qt thread polls ROS without blocking and refreshes at a nominal 10 Hz wall rate. PyQt5 is selected before loading PyQtGraph. Plot time and action elapsed time use ROS simulation seconds. Freshness labels show wall seconds since receipt and publisher discovery. Map, accepted goal and action status are event-driven. Stale command and odometry values become gaps after two seconds. The last map can remain visible offline. A missing map TF hides the robot. Distance integrates successive odometry positions sampled by the GUI since opening or clearing, independently of the pink TF trail. AMCL corrections may shift the trail.  
- Wheel to zoom, drag to pan, **Fit map** to reset. Axes are metres. The green dot is the base and its line points forward. Blue shows the current plan, pink the travelled path and gold the accepted goal. The occupancy image uses row-major data, map resolution, translation and origin yaw.  
- **Pause plots** freezes the rolling plots and their CSV window. Live state, map and separate capture continue. Resume to collect new samples. Set a 5–600 s window. **Clear history** resets plots, travel and trail without deleting files.  
- **Start capture** opens a timestamped dashboard CSV. **Stop capture** closes it. **Export CSV** saves displayed plot history. **Save images** writes four PNGs. The default folder is ./exports. Capture has no control over path_to_csv_recorder.  
- Remap with ROS parameters odom_topic, cmd_vel_topic, map_topic, plan_topic, status_topic, goal_topic, map_frame, base_frame and export_dir. For example append `-p cmd_vel_topic:=/cmd_vel_smoothed` after --ros-args. Use Twist. Map and plan must already be in map_frame. The session uses map.  
- The session publishes a transient-local JSON message only after acceptance. The dashboard matches its UUID against the latest active NavigateToPose status. Other action clients still show status but may have no target marker. The plan endpoint and /goal_pose are never treated as the requested goal. The dashboard cannot send goals.  
 **ROS interfaces and frames**  
  
|  |  |  |  
| - | - | - |  
|   |    |    |  
| **Topic or action** |  **Type** |  **Role** |  
| /clock |  rosgraph_msgs/msg/Clock |  Simulation clock |  
| /scan |  sensor_msgs/msg/LaserScan |  360 rays, lidar_link, 10 Hz configured |  
| /odom |  nav_msgs/msg/Odometry |  DiffDrive pose and twist, 30 Hz configured |  
| /joint_states |  sensor_msgs/msg/JointState |  Wheel joints |  
| /tf, /tf_static |  tf2_msgs/msg/TFMessage |  Dynamic and fixed transforms |  
| /map |  nav_msgs/msg/OccupancyGrid |  Transient-local map server or SLAM |  
| /amcl_pose, /initialpose |  geometry_msgs/msg/PoseWithCovarianceStamped |  Localization estimate and RViz initialization |  
| /plan, /local_plan |  nav_msgs/msg/Path |  Global route and local trajectory |  
| /cmd_vel_nav → /cmd_vel_smoothed → /cmd_vel |  geometry_msgs/msg/Twist |  Controller/behaviors → smoother → collision monitor → Gazebo |  
| /navigate_to_pose |  nav2_msgs/action/NavigateToPose |  Mission request and authoritative result |  
| /navigate_to_pose/\_action/status |  action_msgs/msg/GoalStatusArray |  Goal IDs, acceptance times and states |  
| /edges/rviz_goal |  geometry_msgs/msg/PoseStamped |  RViz panel to session |  
| /edges/instructions |  std_msgs/msg/String |  Session prompts and goal results for RViz |  
| /edges/accepted_goal |  std_msgs/msg/String |  JSON with uuid, frame, x, y, yaw |  
| /turtle1/pose, /turtle1/cmd_vel |  turtlesim/msg/Pose, geometry_msgs/msg/Twist |  Replay feedback and control |  
  
   
   
```  
map    
  └── odom                        AMCL or SLAM Toolbox    
      └── base_footprint          Gazebo DiffDrive via bridge    
          └── base_link           robot_state_publisher (fixed)    
              ├── lidar_link      fixed    
              ├── caster_link     fixed    
              ├── continuous_link left wheel    
              └── continuous_link_2 right wheel    
      
   
```  
The 5 kg body measures 0.70 × 0.50 × 0.30 m. The 0.10 m radius wheels are 0.08 m wide with 0.50 m separation. Both costmaps use x ±0.35 and y ±0.29 m, plus 0.02 m padding. The drive axle is 0.175 m behind the original footprint origin. DiffDrive odometry is an approximation when turning about that offset axle. AMCL corrects drift in map coordinates. Physical dimensions were checked against the design files.  
   
 **Verification run :**  
   
 Run from the sourced workspace root.  
```  
colcon build --symlink-install    
  colcon test    
  colcon test-result --verbose    
  sha256sum -c evidence/final/before.sha256    
      
   
```  
  
|  |  |  
| - | - |  
|   |    |  
| **Check** |  **Observations** |  
| [Build, ](evidence/final/build.txt "evidence/final/build.txt")[test run, ](evidence/final/test.txt "evidence/final/test.txt")[results](evidence/final/results.txt "evidence/final/results.txt") |  Six packages built. Of 15 tests, 11 passed and four copyright checks were skipped. Zero errors or failures. The test runner emitted fork warnings. |  
| [Simulation, ](evidence/final/gz.txt "evidence/final/gz.txt")[ROS graph, ](evidence/final/graph.txt "evidence/final/graph.txt")[TF](evidence/final/tf.txt "evidence/final/tf.txt") |  One Gazebo server and one clock bridge. No backward jumps in 1,754 clock samples. 24 scans with 360 rays each. Connected map to lidar_link and one writer per child across seven TF children. |  
| [RViz mission](evidence/final/final.log "evidence/final/final.log") |  Both lifecycle managers became active in sequence. Used 2D Pose Estimate and Nav2 Goal. The robot drove around the wall to a goal near (2.01, 2.72) with status 4 and error 0. An [earlier two-goal run reached (1.24, 0) and (1.57, 2.69) before the shutdown fix.](evidence/unified/mission.log "evidence/unified/mission.log") |  
| [Dashboard, ](evidence/final/heading.png "evidence/final/heading.png")[CSV, ](evidence/final/csv.txt "evidence/final/csv.txt")[replay](evidence/final/replay.log "evidence/final/replay.log") |  Live map, target, path and plots. [440 rows, 43.90 simulation seconds, 5.363 m, stopped at end. 390 retained, 91 waypoints, 2,075 turtle poses, 33.20 s, RMS path error 0.00066 and endpoint error 0.07093 turtle units.](recordings/edges-20261218-153844-552270.csv "recordings/edges-20261218-153844-552270.csv") |  
| [469-row recording, ](recordings/edges-20261218-015815-835230.csv "recordings/edges-20261218-015815-835230.csv")[trim check, ](evidence/final/skip.txt "evidence/final/skip.txt")[replay](evidence/unified/replay.log "evidence/unified/replay.log") |  Skipped 50 through 4.92 s. Retained 419 starting at 5.00 s. Replay completed with 2,163 poses in 34.75 s. |  
| [Shutdown, ](evidence/final/after.txt "evidence/final/after.txt")[restart, ](evidence/final/restart-graph.txt "evidence/final/restart-graph.txt")[early stop](evidence/final/restart-fixed-after.txt "evidence/final/restart-fixed-after.txt") |  All 25 tracked processes exited. Restart used a fresh partition and one clock. An early Ctrl+C exposed a recorder traceback. After fixing signal handling all 14 early-start processes exited without traceback. The GUI needed launch's SIGTERM fallback on that check. |  
| [Post-fix motion, ](evidence/final/demo.log "evidence/final/demo.log")[shutdown, ](evidence/final/demo-after.txt "evidence/final/demo-after.txt")[CSV, ](evidence/final/demo-csv.txt "evidence/final/demo-csv.txt")[replay](evidence/final/demo-replay.log "evidence/final/demo-replay.log") |  Repeated RViz initialization and sent (2.0, 2.7) through the panel's goal topic. Status 4, error 0. All 25 processes exited without escalation, traceback or orphaned server. [448 rows, 5.248 m, 398 retained. Replay completed with 2,053 poses in 32.85 s.](recordings/edges-20261218-154612-564591.csv "recordings/edges-20261218-154612-564591.csv") |  
| [Preservation](evidence/final/integrity.txt "evidence/final/integrity.txt") |  Checked hashes of existing recordings, robot description, world and map assets. |  
  
   
   
   
 **Limitations**  
- Simulation can run slower than wall time. Each final motion run logged one missed 10 Hz control cycle. These trials cover the supplied maze and selected goals.  
- RViz logged a GLSL sampler error on this machine. The map, scan, robot and route were visible. Temporary missing global transforms are expected before AMCL accepts the initial pose.  
- The idle Nav2 docking server also advertises /cmd_vel. Avoid competing motion commands. The unified launch waits indefinitely for valid localization. If it stays there, check that simulation is playing and repeat the pose estimate at the actual robot position.  
- Replay measures scaled odometry geometry. It skips intermediate pauses and in-place turns and does not reproduce recorded timing. RMS measures distance to the reference polyline. It cannot establish temporal correspondence at crossings.  
- [Earlier mapping evidence covers a partial SLAM grid. The demonstration used the supplied saved map. No new full survey was conducted.](evidence/mapping.txt "evidence/mapping.txt")  
