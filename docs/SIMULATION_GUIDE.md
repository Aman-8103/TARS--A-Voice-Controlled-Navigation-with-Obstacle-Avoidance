# TARS Simulation & Demonstration Guide

This guide walks you step-by-step through installing the required ROS 2 environment on **Ubuntu Linux** (or Ubuntu inside VMware/VirtualBox/WSL2), building the `tars_voice_nav` package, running the Gazebo + RViz2 + Nav2 + Vosk simulation, and capturing screenshots/videos for your final submission.

---

## 1. Recommended Environment

Per the project specification, use one of the standard Ubuntu + ROS 2 LTS stacks:

| Option | Ubuntu Version | ROS 2 Distro | Gazebo Version | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **Recommended** | Ubuntu 22.04 LTS | **ROS 2 Humble** | Gazebo Classic 11 | Uses `gazebo_ros` + `turtlebot3_gazebo` out of the box |
| Alternative | Ubuntu 24.04 LTS | **ROS 2 Jazzy** | Gazebo Harmonic | Note: `tars_bringup.launch.py` targets `gazebo_ros` (Humble). On Jazzy, launch `turtlebot3_gazebo` in Terminal 1 and `tars_nodes_only.launch.py` in Terminal 2. |

> **Windows Note:** You can run Ubuntu 22.04 in **WSL2** (with WSLg GUI support for Gazebo/RViz2) or in **VirtualBox / VMware Workstation**. If using WSL2 without a Windows microphone passed into PulseAudio, pass `use_mic:=false` and drive commands with `voice_cli`.

---

## 2. One-Time Installation (Ubuntu 22.04 + ROS 2 Humble)

If ROS 2 Humble is not yet installed on Ubuntu 22.04, install `ros-humble-desktop` following the official guide (`https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html`), then run:

```bash
# Source ROS 2
source /opt/ros/humble/setup.bash

# Navigate to the project folder
cd "/path/to/TARS- A Voice-Controlled Navigation with Obstacle Avoidance"

# Make setup scripts executable and run them
chmod +x scripts/install_dependencies.sh scripts/setup_vosk.sh
./scripts/install_dependencies.sh
./scripts/setup_vosk.sh
```

Set TurtleBot3 defaults in `~/.bashrc` so you never forget them:
```bash
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
echo 'export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:/opt/ros/humble/share/turtlebot3_gazebo/models' >> ~/.bashrc
source ~/.bashrc
```

---

## 3. Build the ROS 2 Workspace

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Verify the package is discoverable:
```bash
ros2 pkg prefix tars_voice_nav
```

---

## 4. Running the Simulation

### Scenario A: Voice Teleoperation + Reactive LiDAR Obstacle Avoidance (Gazebo + RViz2)

Launch the custom `tars_arena.world` with TurtleBot3 spawned at `(0, 0)` directly facing a box obstacle at `x = 1.6 m`:

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger

ros2 launch tars_voice_nav tars_bringup.launch.py
```

- **With a Microphone:** Speak clearly:
  - `"go forward"` → TurtleBot3 drives forward, detects the red box at `0.70 m` (`CAUTION`), slows down, steers left/right around the box (`AVOIDING`), and continues safely without colliding!
  - `"turn left"` / `"turn right"` → Rotates smoothly.
  - `"faster"` / `"slower"` → Adjusts cruising velocity.
  - `"stop"` or `"emergency stop"` → Halts immediately.
- **Without a Microphone (or to test reproducibly):**
  Pass `use_mic:=false` in Terminal 1:
  ```bash
  ros2 launch tars_voice_nav tars_bringup.launch.py use_mic:=false
  ```
  And in Terminal 2 run the interactive CLI or automated demo:
  ```bash
  source ros2_ws/install/setup.bash
  ros2 run tars_voice_nav voice_cli
  # OR automated scripted demo:
  ros2 run tars_voice_nav voice_cli -- --demo
  ```

---

### Scenario B: Voice-Controlled Autonomous Nav2 Waypoint Navigation

Launch Gazebo, TurtleBot3, Nav2 (AMCL + A* + DWB + Costmaps), RViz2, and TARS nodes together:

```bash
ros2 launch tars_voice_nav tars_bringup.launch.py launch_nav2:=true
```

*(Alternatively, run `tars_bringup.launch.py launch_rviz:=false` in Terminal 1, and `ros2 launch tars_voice_nav tars_nav2.launch.py` in Terminal 2.)*

Now speak (or type in `voice_cli`) any of the registered room waypoints:
- `"navigate to kitchen"` → Autonomous path to `(3.2, 2.4)`
- `"go to office"` → Autonomous path to `(-3.2, 2.4)`
- `"go to warehouse"` → Autonomous path to `(3.2, -2.4)`
- `"go to charging dock"` → Autonomous path to `(-3.2, -2.4)`
- `"return home"` → Returns to `(0.0, 0.0)`
- `"stop"` or `"cancel navigation"` → Immediately cancels the active Nav2 goal.

---

### Scenario C: Live 2D SLAM Mapping (Optional Extension)

To demonstrate building the map live using `slam_toolbox` instead of the pre-generated map:
1. Terminal 1: `ros2 launch tars_voice_nav tars_bringup.launch.py launch_rviz:=false`
2. Terminal 2: `ros2 launch tars_voice_nav tars_slam.launch.py`
3. Drive the robot around the arena using voice commands (`"go forward"`, `"turn left"`, `"turn right"`) and watch the 2D occupancy grid appear in RViz2.
4. Save the map: `ros2 run nav2_map_server map_saver_cli -f my_tars_map`

---

## 5. Useful Monitoring & Verification Commands

Inspect live ROS 2 topics and graphs during your demo (great for screenshots!):

```bash
# View ROS 2 computation graph
rqt_graph

# Echo parsed voice commands & LiDAR safety shield state
ros2 topic echo /tars/voice_command
ros2 topic echo /tars/safety_status
ros2 topic echo /tars/nav_status

# Monitor raw vs. safe velocity commands
ros2 topic echo /tars/cmd_vel_raw
ros2 topic echo /cmd_vel
```

---

## 6. Evidence & Submission Checklist (Deliverables)

Before submitting your project, capture these screenshots / short screen-recording clips while running the simulation:

1. **Gazebo Simulation World:** TurtleBot3 inside `tars_arena.world` facing obstacles.
2. **RViz2 Visualization:** Showing the `/map`, red `/scan` LiDAR points, green `/plan` global path, local costmap, and `/tars/safety_markers` safety ring around the robot.
3. **Terminal Logs / `rqt_graph`:** Showing `voice_command_node` recognizing commands, `obstacle_avoidance_node` transitioning `CLEAR -> CAUTION -> AVOIDING`, and `telemetry_monitor_node` output.
4. **Short Demo Video (30–60 sec):** Screen recording showing a spoken `"go forward"` avoiding the central box, followed by `"navigate to kitchen"` and `"stop"`.

---

## 7. Troubleshooting

- **`TURTLEBOT3_MODEL` not set error:** Run `export TURTLEBOT3_MODEL=burger`.
- **Gazebo fails to spawn TurtleBot3 / black screen:** Ensure `GAZEBO_MODEL_PATH` includes `/opt/ros/$ROS_DISTRO/share/turtlebot3_gazebo/models`, or disable hardware acceleration in VMs via `export LIBGL_ALWAYS_SOFTWARE=1`.
- **Vosk says model not found:** Verify `ls ~/vosk_models/vosk-model-small-en-us-0.15` exists, or pass `vosk_model_path:=/your/path`.
- **No microphone detected in VM/WSL:** Attach the USB/host audio input in VM settings, or launch with `use_mic:=false` and use `ros2 run tars_voice_nav voice_cli`.
- **Nav2 robot doesn't move immediately:** Wait ~5 seconds after launch for AMCL and lifecycle nodes to transition to `ACTIVE` (watch Terminal logs for `Creating bond timer` / `Managed nodes are active`).
