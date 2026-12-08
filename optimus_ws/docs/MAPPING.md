# SLAM Mapping Guide

## Overview

Mapping uses **SLAM Toolbox** (`async_slam_toolbox_node`) configured in `optimus_bot/config/slam.yaml` to generate high-resolution occupancy grids from simulated or real LiDAR and odometry. The asynchronous mapper keeps scan processing responsive while the robot is moving.

On Humble SLAM Toolbox starts mapping immediately. From Jazzy on it is a lifecycle node; `slam.launch.py` configures and activates it automatically (check with `ros2 lifecycle get /slam_toolbox` → `active`).

---

## 1. Mapping Workflow

```text
Start Robot Stack
       ↓
Call /amr/set_mode with MAPPING
       ↓
Pre-Flight Validation Check:
   - /scan active?
   - /odom active?
   - TF odom -> base_link active?
   - TF base_link -> lidar_link active?
       ↓
SLAM Toolbox Process Launched
       ↓
Drive with the gamepad or teleop.launch.py
       ↓
Review the map in RViz
       ↓
Call /amr/map_operation: save_map
       ↓
Map saved to ~/optimus_data/maps/<name>.yaml and <name>.pgm
       ↓
Call /amr/map_operation: serialize_pose_graph
       ↓
SLAM pose graph saved as ~/optimus_data/maps/<name>.posegraph and <name>.data
       ↓
Call /amr/set_mode with READY
```

---

## 2. Pre-Flight Sensor Checks

Before SLAM starts, `amr_system_manager` automatically verifies all requirements:

1. `/scan` received within the last 2 s
2. `/odom` received within the last 2 s
3. TF `odom -> base_link` present
4. TF `base_link -> lidar_link` present

If any prerequisite fails, the state machine rejects the transition and returns an actionable error message.

---

## 3. Saving Maps

Maps are stored in `~/optimus_data/maps/` (the `maps_dir` argument of `bringup.launch.py`), outside the workspace so rebuilds never touch them. Maps shipped with the package (`optimus_bot/maps/`) are also listed on `/amr/maps`.

```bash
ros2 service call /amr/map_operation optimus_bot/srv/MapOperation \
  "{operation: save_map, map_name: warehouse_main}"
ros2 service call /amr/map_operation optimus_bot/srv/MapOperation \
  "{operation: serialize_pose_graph, map_name: warehouse_main}"
```

To resume a serialized map, call `/amr/map_operation` with `resume_mapping` and
the map name. This starts SLAM and loads the pose graph.

For debugging, a map can also be saved without the system manager:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/optimus_data/maps/warehouse_main --ros-args -p save_map_timeout:=10.0
```
