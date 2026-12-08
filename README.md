# Optimus AMR

**A low-cost ROS 2 autonomous mobile robot for warehouse transport: SLAM mapping, Nav2 navigation, IMU-fused odometry, a custom ZLAC8015D motor driver, and offline voice control.**

![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E?logo=ros)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![License](https://img.shields.io/badge/License-Apache%202.0-blue)
[![CI](https://github.com/thirun30-dev/o1/actions/workflows/ci.yml/badge.svg)](https://github.com/thirun30-dev/o1/actions/workflows/ci.yml)

> Formerly known as **BumbleB**.

---

## Overview

Optimus is a differential-drive AMR built to carry a storage container between named warehouse locations (shelves, stations). An operator maps the warehouse with SLAM, saves locations by name, and then dispatches the robot with ROS 2 services, a goal click in RViz, a saved location, or by saying *"Optimus, go to shelf 1"*.

The project covers the full stack:

- **Hardware driver**: a from-scratch ros2_control plugin that speaks Modbus RTU over RS-485 to the ZLAC8015D dual-motor driver
- **Robot software**: kinematics, odometry, TF, a system state machine, process supervision, map and location management
- **Autonomy**: SLAM Toolbox for mapping, AMCL for localization, Nav2 for path planning and obstacle avoidance
- **Operator interface**: a web and Android dashboard, ROS 2 services and topics, a gamepad, and an offline voice assistant
- **Simulation**: Gazebo Classic and a Gazebo Sim warehouse world with obstacle and traffic tests

## Features

| Area | What it does |
|---|---|
| Mapping | Start and stop SLAM Toolbox with a service call, with pre-flight checks on `/scan`, `/odom` and TF, then save maps without a terminal |
| Localization | Map Server + AMCL, set the initial pose from RViz or a service |
| Navigation | Nav2 goals from RViz or a service, or go to saved named locations |
| State machine | `OFF → BOOTING → READY → MAPPING / LOCALIZATION / NAVIGATION → ERROR / EMERGENCY_STOP`, with validated transitions |
| Safety | Hardware stop button (cuts motor power), software E-stop, 0.5 s `cmd_vel` timeout, velocity limits clamped to the motor's 350 RPM peak |
| Teleoperation | USB / Bluetooth gamepad with a deadman button, or the keyboard |
| Web dashboard | Browser and Android operator app: mapping, pose estimate, waypoints, joystick, telemetry ([guide](web_dashboard/README.md)) |
| Voice | Offline wake-word commands (Vosk, Indian-English model) and spoken replies (Piper / espeak) |
| Diagnostics | Sensor and robot health on `/amr/system_health` |

---

## System architecture

```
   web dashboard · ROS 2 services / topics · RViz · gamepad · voice
                       │ ROS 2 Humble / Jazzy
      ┌────────────────┼──────────────────┬──────────────────┐
      ▼                ▼                  ▼                  ▼
┌─────────────┐ ┌──────────────┐ ┌────────────────┐ ┌───────────────┐
│   System    │ │   Location   │ │ optimus_voice  │ │ Drivetrain    │
│   Manager   │ │   Manager    │ │ (Vosk + Piper) │ │ node (C++)    │
│ FSM, health,│ │ named poses, │ └────────────────┘ │ kinematics,   │
│ processes   │ │ Nav2 goals   │                    │ odometry      │
└──────┬──────┘ └──────────────┘                    └───────┬───────┘
       │ starts / stops                                     │
       ▼                                                    ▼
┌──────────────────────────────┐            ┌──────────────────────────────┐
│ SLAM Toolbox │ AMCL │ Nav2   │            │ ros2_control + zlac_drive    │
└──────────────▲───────────────┘            │ Modbus RTU over RS-485       │
               │                            └──────────────┬───────────────┘
   /scan (front 180°) and TF                               ▼
   from wheel + IMU EKF                ZLAC8015D driver → 2 × ZLTECH hub motors
                                       (or Gazebo in simulation)
```

---

## Hardware

| Item | Detail |
|---|---|
| Body | 600 × 400 × 300 mm, 4 corner casters, storage container on the top deck |
| Drive | 2 × ZLTECH ZLLG65ASM250 V1.0 hub motors (configured: 131 mm wheel diameter, 265 mm apart; diameter still to be checked on the robot) |
| Motor driver | ZLAC8015D, RS-485 via a USB adapter at 115200 baud |
| LiDAR | RPLidar A1M8, mounted on top at the front, front 180° used |
| Gamepad | USB / Bluetooth; hold LB to drive, RB for turbo |
| Odometry | Wheel-speed feedback from the ZLAC8015D, fused with the MPU9250 gyro |
| IMU | MPU9250 on the Raspberry Pi I2C pins ([guide](optimus_ws/docs/hardware/PI_IMU.md)) |
| Battery | 25.6 V nominal, 15 Ah, 20 A BMS |
| Computer | Raspberry Pi 5 (8 GB), Ubuntu 24.04, ROS 2 Jazzy; an Ubuntu 22.04 laptop (Humble) also works |
| Speed limits | 0.5 m/s linear, 1.0 rad/s angular (software) |

**Planned:** an ESP32-S2 sensor hub (IMU, rear ToF sensors, battery monitor, E-stop sense). Until the battery monitor is fitted, the reported battery level is **simulated**.

### Software configuration

| Area | Setting | File (in `optimus_ws/src/optimus_bot/`) |
|---|---|---|
| Motor driver link | Modbus RTU, 115200 baud, slave ID 1 | `description/control/real_hardware.xacro` |
| Motor control | 25 Hz, 0.5 s `cmd_vel` timeout | `config/drivetrain.yaml`, `config/controllers.yaml` |
| Gamepad speeds | 0.2 m/s, 0.6 rad/s (turbo 0.4 m/s, 1.0 rad/s) | `config/joystick.yaml` |
| IMU | I2C bus 1, address 0x68, 50 Hz | `config/pi_imu.yaml` |
| Odometry fusion | Wheel speeds + gyro, EKF at 30 Hz | `config/ekf.yaml` |
| LiDAR scan | Front 180°, rotated 180° to match the mounting | `launch/lidar.launch.py` |
| Mapping | SLAM Toolbox, 5 cm resolution, 12 m range | `config/slam.yaml` |
| Localization | AMCL, 500–2000 particles | `config/localization.yaml`, `config/nav2.yaml` |
| Planning and control | NavFn planner, DWB with rotation shim | `config/nav2.yaml` |
| Costmaps | 0.6 × 0.4 m footprint, 0.55 m inflation, 4 × 4 m local window | `config/nav2.yaml` |
| Goal tolerance | 0.15 m, 0.2 rad | `config/nav2.yaml` |

### 3D design

The full robot was modelled in SOLIDWORKS. The CAD files are in [`O1_design/`](O1_design/):

| File | Contents |
|---|---|
| `O1.SLDASM` | Top-level assembly of the complete robot |
| `Body.SLDPRT` | Chassis body with the open storage bay on the top deck |
| `ZLLG65ASM250 V1.0 SINGLE SHAFT.SLDPRT` | ZLTECH hub drive motor |
| `Castor wheel SCtkb-75.SLDPRT` | Corner caster wheel (×4) |
| `12.SLDPRT` | LiDAR with its mount |

<p align="center">
  <img src="O1_design/Images/isometric.png" alt="Optimus, isometric view" width="80%">
</p>

| Front | Back |
|---|---|
| ![Front view](O1_design/Images/front.png) | ![Back view](O1_design/Images/back.png) |
| **Left** | **Right** |
| ![Left view](O1_design/Images/left.png) | ![Right view](O1_design/Images/right.png) |
| **Top** | **Bottom** |
| ![Top view](O1_design/Images/top.png) | ![Bottom view](O1_design/Images/bottom.png) |

---

## Repository structure

```text
.
├── O1_design/                      # SOLIDWORKS CAD (assembly, parts) and view screenshots
├── web_dashboard/                  # Web and Android operator app, and its server on the Pi
├── optimus_ws/                     # ROS 2 workspace
│   ├── src/
│   │   ├── optimus_bot/            # URDF, launch, config, drivetrain node, managers, IMU node
│   │   ├── zlac_drive/             # ZLAC8015D Modbus ros2_control hardware plugin
│   │   ├── optimus_voice/          # Voice commands and text-to-speech
│   │   └── optimus_sim/            # Gazebo Sim warehouse and obstacle tests (Jazzy only)
│   ├── locations/                  # Sample saved locations
│   ├── tools/                      # Hardware test scripts, systemd service
│   └── docs/                       # Full documentation
└── .github/                        # CI
```

### ROS 2 packages

| Package | Language | Purpose |
|---|---|---|
| `optimus_bot` | C++ / Python | Robot description, drivetrain kinematics and odometry, system manager (state machine), location manager, scan filter, Pi IMU node, launch files, Nav2/SLAM/AMCL configs, custom services (`SetMode`, `MapOperation`, `NavigateToPose`, `SetInitialPose`) |
| `zlac_drive` | C++ | ros2_control `SystemInterface` for the ZLAC8015D: termios serial, Modbus RTU with CRC-16, register map, diagnostics, gtest suite |
| `optimus_voice` | Python | Vosk speech recognition, intent parser, Piper/espeak TTS, waypoint commands |
| `optimus_sim` | Python | Gazebo Sim warehouse world, Nav2 parameters, obstacle spawning and traffic tests |

---

## Getting started

### Prerequisites

- Ubuntu 24.04 + ROS 2 **Jazzy** (on the robot), or Ubuntu 22.04 + ROS 2 **Humble**
- A USB-to-RS485 adapter and an RPLidar A1M8 (for the physical robot)

### 1. Build the workspace

```bash
git clone https://github.com/thirun30-dev/o1.git
cd o1/optimus_ws
source /opt/ros/$ROS_DISTRO/setup.bash

# optimus_sim needs Gazebo Sim, which is Jazzy-only
[ "$ROS_DISTRO" = humble ] && touch src/optimus_sim/COLCON_IGNORE

rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

Saved maps and locations are kept in `~/optimus_data/` so they survive rebuilds:

```bash
mkdir -p ~/optimus_data/{maps,locations}
```

### 2. Launch the robot

```bash
# Physical robot: drivetrain, robot state publisher, LiDAR, IMU fusion, managers
ros2 launch optimus_bot bringup.launch.py

# With voice commands
ros2 launch optimus_bot bringup.launch.py use_voice:=true

# Simulated robot
ros2 launch optimus_bot bringup.launch.py simulation:=true use_sim_time:=true
```

The IMU is wired to the Raspberry Pi. If bringup runs on another computer, also run `ros2 launch optimus_bot pi_imu.launch.py` on the Pi. Use `imu_fusion:=false` for wheel-only odometry.

You don't need separate terminals for SLAM, localization or Nav2: the system manager starts and stops them.

---

## Typical workflow

1. **Map**: start mapping, drive the robot around, then save the map.

   ```bash
   ros2 service call /amr/set_mode optimus_bot/srv/SetMode "{mode: MAPPING}"
   ros2 service call /amr/joystick/enable std_srvs/srv/SetBool "{data: true}"   # gamepad: hold LB
   ros2 service call /amr/map_operation optimus_bot/srv/MapOperation "{operation: save_map, map_name: warehouse_main}"
   ```

2. **Localize**: load the map, then set the initial pose (RViz *2D Pose Estimate* or `/amr/set_initial_pose`).

   ```bash
   ros2 service call /amr/set_mode optimus_bot/srv/SetMode "{mode: LOCALIZATION, map_name: warehouse_main}"
   ```

3. **Navigate**: use RViz *Nav2 Goal*, call the service, or say *"Optimus, go to shelf 1"*.

   ```bash
   ros2 service call /amr/navigate_to_pose optimus_bot/srv/NavigateToPose "{x: 2.0, y: 1.0, yaw: 1.57}"
   ```

4. **Stop**: `ros2 service call /amr/emergency_stop std_srvs/srv/Trigger` or the hardware stop button.

---

## Simulation

```bash
# Robot in the Gazebo obstacle world
ros2 launch optimus_bot simulation.launch.py

# Warehouse world (Jazzy + Gazebo Sim)
ros2 launch optimus_sim warehouse.launch.py
```

See [Simulation Guide](optimus_ws/docs/SIMULATION.md) for the obstacle and traffic tests.

---

## Testing

```bash
cd optimus_ws
colcon build --symlink-install            # builds with tests enabled
colcon test && colcon test-result --verbose
```

The tests include:

- **zlac_drive**: gtest suites for the Modbus client, driver, motor model and hardware interface
- **optimus_bot**: URDF and launch-file checks, IMU, sensor hub and UMBmark tests
- **optimus_voice**: intent-parser tests
- **optimus_sim**: package file checks

Manual hardware test plans for motors, LiDAR, SLAM, navigation and odometry calibration are in [`optimus_ws/docs/testing/`](optimus_ws/docs/testing/).

---

## Documentation

| Guide | Topic |
|---|---|
| [Architecture](optimus_ws/docs/ARCHITECTURE.md) | Components, topics, services, actions, TF tree |
| [Setup](optimus_ws/docs/SETUP.md) | Platforms, dependencies, build and tests |
| [Raspberry Pi](optimus_ws/docs/RASPBERRY_PI.md) | Wiring, Pi setup, first power-up, autostart |
| [Pi IMU](optimus_ws/docs/hardware/PI_IMU.md) | MPU9250 wiring, checks and fusion |
| [Simulation](optimus_ws/docs/SIMULATION.md) | Gazebo Classic / Gazebo Sim |
| [Mapping](optimus_ws/docs/MAPPING.md) | SLAM Toolbox, pre-flight checks, saving maps |
| [Localization](optimus_ws/docs/LOCALIZATION.md) | Map Server, AMCL, initial pose |
| [Navigation](optimus_ws/docs/NAVIGATION.md) | Nav2, costmaps, planner, goals |
| [Hardware Migration](optimus_ws/docs/HARDWARE_MIGRATION.md) | Moving from simulation to the physical robot |
| [Real Robot Operation](optimus_ws/docs/REAL_ROBOT_OPERATION.md) | Bringup, operations, service calls |
| [RS-485 Wiring](optimus_ws/docs/hardware/rs485_wiring.md) | Motor driver connection and troubleshooting |
| [ZLAC8015D Protocol](optimus_ws/docs/hardware/zlac8015d_protocol.md) | Modbus registers and commands |

Each package also has its own README under `optimus_ws/src/`.

---

## Roadmap

- [ ] ESP32-S2 sensor hub: IMU, rear ToF sensors, real battery monitor, E-stop sense
- [x] IMU + wheel odometry fusion (robot_localization EKF)
- [ ] `twist_mux` so the software E-stop locks out every velocity source
- [ ] Multi-robot fleet dispatching

---

## Author

**Thirunavukkarasu Veeramani**, B.E. Robotics and Automation, Rajalakshmi Engineering College, Chennai
GitHub: [@thirun30-dev](https://github.com/thirun30-dev)

## License

Licensed under the [Apache License 2.0](optimus_ws/src/optimus_bot/LICENSE).
