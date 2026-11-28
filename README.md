# TARS — Voice-Controlled Navigation with Obstacle Avoidance

> **ROS 2 & Robotics Simulation Project (Project No. 15)**  
> Offline voice-controlled & autonomous navigation of a custom **4-slab TARS Monolith Robot** inside a **9-Ward 3D Gazebo Harmonic Building** using **ROS 2 Jazzy**, **Nav2**, **360° LiDAR**, **RViz2**, and **Vosk ASR**.

---

## Live Simulation Demo

![TARS Voice Navigation Demo](docs/TARS%20Demo.gif)

*Live Gazebo Harmonic + RViz2 + Nav2 autonomous voice-guided traversal with 5-sector LiDAR obstacle avoidance across the 9-ward environment.*

---

## System Architecture

```mermaid
flowchart LR
    V["Microphone (Vosk 16 kHz)<br/>or voice_cli"] -->|"/tars/voice_text_input"| VC["voice_command_node<br/>(Intent Parser + Grammar)"]
    VC -->|"MOVE /tars/cmd_vel_raw"| OA["obstacle_avoidance_node<br/>(5-Sector LiDAR Shield)"]
    VC -->|"NAV_WAYPOINT /tars/voice_command"| NC["nav2_commander_node<br/>(9-Ward YAML + Ward Markers)"]
    NC -->|"NavigateToPose"| N2["7-Node Nav2 Stack<br/>(AMCL, A*, DWB)"]
    GZ["Gazebo Harmonic<br/>(tars_wards.sdf + tars_robot)"] <-->|"ros_gz_bridge"| BR["/scan, /odom, /tf,<br/>/cmd_vel (TwistStamped)"]
    BR -->|"/scan"| OA
    OA -->|"/cmd_vel (teleop)"| BR
    N2 -->|"/cmd_vel (Nav2)"| BR
    OA -->|"/tars/safety_markers"| RV["RViz2 Visualization"]
    NC -->|"/tars/ward_markers"| RV
    OA -->|"/tars/safety_status"| TM["telemetry_monitor_node"]
    NC -->|"/tars/nav_status"| TM
```

---

## Key Features

### 1. Custom 4-Slab TARS Monolith Robot (`tars_robot`)
* Interstellar-inspired 4-slab dark gunmetal chassis (`0.14 m × 0.21 m × 0.42 m`) with a glowing **cyan front display panel** (`+X` forward indicator).
* Top-mounted **360° `gpu_lidar`** at `z = 0.445 m` (unobstructed planar scan below all `0.60–1.25 m` obstacles and walls).
* Differential-drive kinematics with `1 mm` caster clearance for full wheel traction, natively bridged to ROS 2 Jazzy via `ros_gz_bridge` (`geometry_msgs/msg/TwistStamped` on `/cmd_vel`).

### 2. Custom 9-Ward 3D Gazebo Building (`tars_wards.sdf`)
* `14 m × 12 m` enclosed indoor environment featuring two main vertical corridors, cross-corridors, **9 walled wards with `1.4 m` doorways**, corner-tucked 3D furniture, and **violet corridor obstacles** (bars and cylindrical pillars).
* **3D PBR Floor & Doorway Nameplates** in Gazebo + **floating color-coded ward labels** in RViz2 (`/tars/ward_markers`) that highlight the active destination in bright green.
* Pixel-aligned `0.05 m/px` occupancy map (`tars_wards.yaml` + `tars_wards.pgm`) for Nav2 localization and planning.

### 3. Offline Constrained-Grammar Speech Recognition
* Runs 100% locally via **Vosk (`vosk-model-small-en-us-0.15`)** with a dynamically generated JSON command grammar for high recognition accuracy.
* Supports optional wake-word gating while keeping safety-critical `"stop"` / `"emergency stop"` commands always active.
* Includes `voice_cli` for interactive typing or automated `--demo` playback when running without a microphone.

### 4. Dual-Layer Collision-Free Navigation (2x Speed Profile)
* **Voice Teleoperation + 5-Sector LiDAR Safety Shield (`15 Hz`):** Partitions `/scan` into `front`, `front_left`, `front_right`, `left`, `right`, and `rear` sectors:
  * **`CLEAR` (`> 0.80 m`):** Passes teleop velocity (`0.36 m/s`, up to `0.48 m/s` with `"faster"`).
  * **`CAUTION` (`0.40 m – 0.80 m`):** Scales forward speed proportionally and steers toward the wider lateral clearance.
  * **`AVOIDING` (`<= 0.40 m`):** Halts forward motion and pivots cleanly around the obstacle using `0.12 m` directional hysteresis.
  * **`EMERGENCY_STOP`:** Latches zero velocity on voice command or boxed-in detection, and guards reverse motion (`<= 0.32 m`).
* **7-Node Nav2 Stack (`0.44 m/s`):** Clean `map_server`, `amcl`, `planner_server` (Navfn), `controller_server` (DWB), `behavior_server`, `bt_navigator`, and `waypoint_follower` with instant voice preemption.

---

## 9-Ward Navigation Map & Waypoints

| Ward No. | Name | Map Coordinates `(x, y, yaw)` | Example Voice Commands |
| :---: | :--- | :--- | :--- |
| **1** | **Office** | `(-5.3, 4.1, 3.14)` | `"go to office"`, `"go to ward 1"` |
| **2** | **Kitchen** | `(-5.3, 0.0, 3.14)` | `"go to kitchen"`, `"go to ward 2"` |
| **3** | **House** | `(-5.3, -4.0, 3.14)` | `"go to house"`, `"go to ward 3"` |
| **4** | **School** | `(0.0, -0.1, 0.0)` | `"go to school"`, `"go to ward 4"` |
| **5** | **Office-2** | `(0.0, 4.3, 0.0)` | `"go to office two"`, `"go to ward 5"` |
| **6** | **Hospital** | `(0.0, -4.3, 0.0)` | `"go to hospital"`, `"go to ward 6"` |
| **7** | **Market** | `(5.3, 0.0, 0.0)` | `"go to market"`, `"go to ward 7"` |
| **8** | **Shop** | `(5.3, 4.1, 0.0)` | `"go to shop"`, `"go to ward 8"` |
| **9** | **Playground** | `(5.3, -4.0, 0.0)` | `"go to playground"`, `"go to ward 9"` |
| **—** | **Home (Spawn)** | `(-2.7, -3.2, 0.0)` | `"return home"`, `"go home"` |

---

## Supported Motion & Control Commands

| Command Phrase | Intent | Behavior |
| :--- | :--- | :--- |
| `"go forward"`, `"move forward"`, `"straight"` | `MOVE` | Drives continuously at `0.36 m/s` while avoiding obstacles |
| `"backward"`, `"reverse"`, `"back up"` | `MOVE` | Reverses with rear LiDAR safety protection (`0.32 m`) |
| `"turn left"` / `"turn right"` | `MOVE` | Rotates smoothly in place (`1.10 rad/s`) |
| `"forward left"` / `"forward right"` | `MOVE` | Curved arc motion |
| `"faster"` / `"slower"` | `SPEED_UP` / `SLOW_DOWN` | Adjusts cruising speed (`0.12 – 0.48 m/s`) |
| `"stop"`, `"halt"`, `"emergency stop"` | `STOP` / `EMERGENCY_STOP` | Immediately halts robot and cancels any active Nav2 goal |
| `"cancel navigation"` | `CANCEL_NAV` | Cancels active Nav2 goal |

---

## Quick Start (Ubuntu 24.04 + ROS 2 Jazzy)

### Mode 1: Live Microphone Voice Control (1 Terminal)
```bash
ros2 launch tars_voice_nav tars_bringup.launch.py launch_nav2:=true
```
Wait ~10–15 seconds until the 9-ward map and Local Costmap appear in RViz2, then speak commands clearly into your microphone (`"go forward"`, `"stop"`, `"go to hospital"`, `"go to school"`).

### Mode 2: Typing / CLI Mode (2 Terminals — No Microphone Needed)
**Terminal 1:**
```bash
ros2 launch tars_voice_nav tars_bringup.launch.py use_mic:=false launch_nav2:=true
```
**Terminal 2:**
```bash
ros2 run tars_voice_nav voice_cli
```

### Clean Shutdown
Press `Ctrl + C` in the launch terminal. To force-clean any leftover simulation processes:
```bash
pkill -9 -f "gz sim" ; pkill -9 -f "rviz2" ; pkill -9 -f "nav2" ; pkill -9 -f "tars"
```

---

## First-Time Installation & Build

For a fresh Ubuntu 24.04 machine, run the one-shot setup script:
```bash
chmod +x scripts/*.sh
./scripts/ubuntu_jazzy_full_setup.sh
```
See [docs/SIMULATION_GUIDE.md](docs/SIMULATION_GUIDE.md) for detailed VMware/Ubuntu setup, `rqt_graph` visualization, and troubleshooting.

---

## Repository Structure

```text
TARS- A Voice-Controlled Navigation with Obstacle Avoidance/
├── README.md
├── ROS_Robotics_Simulation_Individual_Projects (1).pdf
├── docs/
│   ├── TARS Demo.gif                   # Live Gazebo + RViz2 simulation demo GIF
│   ├── TARS_Project_Report.pdf         # Final academic report with architecture & plots
│   └── SIMULATION_GUIDE.md             # Setup, simulation & demo guide
├── ros2_ws/
│   └── src/tars_voice_nav/
│       ├── config/                     # tars_params, nav2_params, waypoints, gz_bridge
│       ├── launch/                     # tars_bringup, tars_nodes_only, tars_nav2, tars_slam
│       ├── maps/                       # tars_wards.{yaml,pgm} & tars_arena.{yaml,pgm}
│       ├── models/                     # tars_robot SDF & tars_ward_signs PBR textures
│       ├── rviz/                       # tars_navigation_map.rviz & tars_navigation.rviz
│       ├── tars_voice_nav/
│       │   ├── core/                   # Pure-Python intent_parser, obstacle_avoidance, nav_waypoints
│       │   └── nodes/                  # voice_command, obstacle_avoidance, nav2_commander, telemetry, voice_cli
│       ├── test/                       # 16 automated pytest unit & closed-loop tests
│       ├── urdf/                       # tars_robot.urdf
│       └── worlds/                     # tars_wards.sdf & tars_arena.world
└── scripts/
    ├── ubuntu_jazzy_full_setup.sh      # One-shot ROS 2 Jazzy + TurtleBot3 + Nav2 + Vosk setup
    ├── install_dependencies.sh
    └── setup_vosk.sh
```

---

## Verification

Run the local unit and closed-loop 2D verification test suite (`16/16 passed`):
```bash
python -m pytest -p no:cacheprovider ros2_ws/src/tars_voice_nav/test -v
```
