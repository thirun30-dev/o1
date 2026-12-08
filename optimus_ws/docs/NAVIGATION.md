# Nav2 Autonomous Navigation Guide

## Overview

Autonomous warehouse navigation is implemented using **Nav2** configured specifically for the Optimus robot footprint ($0.60\,\text{m}\times0.40\,\text{m}$) in `optimus_bot/config/nav2.yaml`.

---

## 1. Nav2 Stack Architecture

`navigation.launch.py` starts exactly these nodes under
`lifecycle_manager_navigation` (it does not include nav2_bringup's
`navigation_launch.py`, which from Jazzy on also starts collision monitor,
docking and route servers that Optimus does not configure):

| Node | Role |
|---|---|
| `planner_server` | Global planner: NavFn (A*) on the global costmap |
| `controller_server` | Local controller: RotationShim + DWB, output `/cmd_vel_nav` |
| `smoother_server` | Path smoothing |
| `behavior_server` | Recoveries: Spin, BackUp, DriveOnHeading, Wait |
| `bt_navigator` | Behavior-tree navigator (`/navigate_to_pose`, `/navigate_through_poses`) |
| `waypoint_follower` | `/follow_waypoints` |
| `velocity_smoother` | `/cmd_vel_nav` → `/cmd_vel` (max 0.5 m/s, 1.0 rad/s, reverse 0.2 m/s) |

- **Costmaps**:
  - Global: Static layer + Obstacle layer (/scan) + Inflation layer (radius 0.55 m)
  - Local: Rolling window (4 m × 4 m) + Obstacle layer + Inflation layer
- **Footprint**: Matches the chassis: `"[ [0.3, 0.2], [0.3, -0.2], [-0.3, -0.2], [-0.3, 0.2] ]"`
- **Goal tolerance**: 0.15 m, 0.20 rad
- **Plugin names**: `config/nav2.yaml` uses the Humble spellings
  (`nav2_behaviors/Spin`); on newer distros the launch file translates them to
  `nav2_behaviors::Spin` automatically.

---

## 2. Setting Goals

- **RViz "Nav2 Goal"** publishes `/goal_pose`, which Nav2's BT navigator handles
  directly.
- **Service:** `ros2 service call /amr/navigate_to_pose optimus_bot/srv/NavigateToPose "{x: 2.0, y: 1.0, yaw: 1.57}"`
- **Saved location:** publish `{"action": "navigate_to_location", "name": "Shelf 1"}`
  as a `std_msgs/String` on `/amr/location_command` (`save_location` saves the current pose),
  or say "Optimus, go to ..." (voice keeps its own list of places).

Progress is reported on `/amr/navigation_status`
(`PLANNING` → `NAVIGATING` → `SUCCEEDED` / `FAILED` / `CANCELED`).

---

## 3. Canceling or Pausing Navigation

- Call `/amr/cancel_navigation`, `/amr/stop_navigation` or `/amr/emergency_stop`.
- The active goal is canceled via the Nav2 action interface (also when it has
  not been accepted yet).
