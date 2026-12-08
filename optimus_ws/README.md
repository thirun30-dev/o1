# Optimus AMR — Autonomous Warehouse Navigation

*(formerly BumbleB)*

An industrial Autonomous Mobile Robot (AMR) system for warehouse logistics built on **ROS 2** (Humble on the robot, Jazzy also supported) with optional **voice control**.

---

## System Overview

```text
 ROS 2 services / RViz / gamepad / voice
        -> system manager, location manager
        -> SLAM Toolbox | AMCL | Nav2
        -> drivetrain node -> ros2_control (zlac_drive) -> ZLAC8015D

 RPLidar -> /scan (front 180 deg)      MPU9250 + wheel odometry -> EKF -> odom TF
```

---

## Robot Hardware

| Item | Detail |
|---|---|
| Body | 600 × 400 × 300 mm box, 4 corner casters, 2 ZLTECH hub motors in the middle, storage container on the top deck |
| Drive | 2 × ZLTECH ZLLG50ASM200 V2.0 hub motors (131 mm wheels, 265 mm apart), ZLAC8015D driver, RS485 (USB adapter, 115200 baud) → robot computer |
| LiDAR | RPLidar A1M8 on top of the body at the front end, front 180° used (container sits below the scan plane) |
| Odometry | ZLAC8015D wheel speed feedback, integrated by `optimus_drivetrain_node` |
| Battery | 25.6 V nominal, 15 Ah, BMS 20 A |
| Sensor hub | Arduino Nano over USB: 4 × VL53L0X ToF (front, rear, left, right), MPU9250 IMU, E-stop button sense, battery voltage; see [Sensor hub guide](docs/hardware/SENSOR_HUB.md) |
| Safety | Hardware stop button (cuts motor power, also read by the sensor hub); software E-STOP and 0.5 s command timeout |
| Computer | Robot laptop (Ubuntu 22.04 + ROS 2 Humble) or Raspberry Pi 4/5 - see [Raspberry Pi guide](docs/RASPBERRY_PI.md) |
| Limits | 0.5 m/s, 1.0 rad/s (software); 350 RPM motor ceiling |

**LiDAR field of view:** `/scan` carries the front 180° (±90° from +X). Pass `lidar_fov_deg:=360` for the full scan. The LiDAR no longer sees behind the robot, so only the ToF sensors cover reversing. Measure and update `lidar_x` / `lidar_z` in `description/sensors/lidar.xacro` and the container size in `description/base/base.xacro` — current values are estimates.

**Sensor hub:** the Arduino Nano hub feeds the ToF sensors into a Nav2 costmap layer, reports the hardware E-stop button and measures the battery; see [docs/hardware/SENSOR_HUB.md](docs/hardware/SENSOR_HUB.md). Without the hub connected, the reported battery is simulated.

**IMU:** an MPU9250 on the Pi I2C pins is fused with wheel odometry by default; see [docs/hardware/PI_IMU.md](docs/hardware/PI_IMU.md).

---

## Workspace Structure

```text
~/optimus_ws/
├── src/
│   ├── optimus_bot/             # Robot package: URDF, launch, config, managers, drivetrain node
│   │   ├── config/              # drivetrain.yaml, controllers.yaml, nav2.yaml, slam.yaml, localization.yaml, lidar.yaml
│   │   ├── description/         # URDF/Xacro: body, wheels, LiDAR, real + simulated ros2_control
│   │   ├── launch/              # bringup, real_robot, lidar, simulation, slam/mapping, localization, navigation, pi_imu
│   │   ├── scripts/             # system_manager_node.py, location_manager_node.py, front_scan_filter.py
│   │   ├── src/                 # drivetrain_node.cpp (kinematics, odometry, TF)
│   │   └── worlds/, tools/      # simulation worlds and the Classic -> Gazebo Sim world converter
│   ├── zlac_drive/              # ZLAC8015D Modbus ros2_control hardware driver
│   ├── optimus_voice/           # Voice commands ("Optimus, go to ...")
│   └── optimus_sim/             # Gazebo Sim warehouse + obstacle tests (Jazzy only)
├── tools/                       # Hardware test scripts, systemd service
└── docs/                        # Documentation

~/optimus_data/                  # Created at runtime, survives rebuilds
├── maps/                        # Saved maps (.yaml, .pgm, .posegraph, .data)
└── locations/                   # warehouse_locations.yaml
```


---

## Quick Start

### 0. Migrating from BumbleB

The package is now `optimus_bot` and the workspace `optimus_ws`. On the robot computer:

```bash
mv ~/bumbleb_ws ~/optimus_ws && cd ~/optimus_ws && rm -rf build install log
mv ~/bumbleb_data ~/optimus_data 2>/dev/null || mkdir -p ~/optimus_data/{maps,locations}
sudo systemctl disable --now bumbleb-bringup 2>/dev/null   # old service, if installed
```

### 1. Install dependencies and build

```bash
cd ~/optimus_ws
source /opt/ros/$ROS_DISTRO/setup.bash
[ "$ROS_DISTRO" = humble ] && touch src/optimus_sim/COLCON_IGNORE   # Gazebo Sim package is Jazzy-only
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

### 2. Launch the Physical Robot System

Start the ZLAC drivetrain, robot-state publisher, RPLIDAR, IMU fusion, system manager and location manager with one command:

```bash
ros2 launch optimus_bot bringup.launch.py                 # add use_voice:=true for voice commands
```

The default is `simulation:=false` and `use_sim_time:=false`. The system manager starts and stops SLAM, localization and Nav2 on request (see [Real Robot Operation](docs/REAL_ROBOT_OPERATION.md)). For the simulated robot use `simulation:=true use_sim_time:=true`.


---

## Documentation Index

Detailed guides are available in the [`docs/`](docs/) directory:

- [Architecture Guide](docs/ARCHITECTURE.md) — System components, ROS 2 topics, services, actions, and TF tree.
- [Setup & Installation](docs/SETUP.md) — Supported platforms, dependencies, build and tests.
- [Raspberry Pi Guide](docs/RASPBERRY_PI.md) — Wiring, Pi setup, first power-up, autostart.
- [Simulation Guide](docs/SIMULATION.md) — Robot simulation (Gazebo Classic / Gazebo Sim) and the warehouse simulation.
- [Mapping Guide](docs/MAPPING.md) — SLAM Toolbox mapping, pre-flight checks, and map saving.
- [Localization Guide](docs/LOCALIZATION.md) — Map Server, AMCL, and pose initialization.
- [Navigation Guide](docs/NAVIGATION.md) — Nav2 stack, costmaps, planner, and click-to-nav.
- [Hardware Migration Guide](docs/HARDWARE_MIGRATION.md) — Transferring from Gazebo simulation to physical AMR.
- [Physical Robot Operation](docs/REAL_ROBOT_OPERATION.md) — Real-robot bringup, operations and ROS service requests.
- [RS-485 Wiring](docs/hardware/rs485_wiring.md) — Motor driver connection and serial troubleshooting.
- [Sensor Hub](docs/hardware/SENSOR_HUB.md) — Arduino Nano with ToF, IMU, E-stop sense and battery monitor: wiring, flashing, calibration.
- Package READMEs: `src/optimus_bot`, `src/zlac_drive`, `src/optimus_voice`, `src/optimus_sim`.
