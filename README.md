# ROS 2 Jazzy + Gazebo Harmonic Navigation Guide

A modular, stage-by-stage reference for building a 2D/3D Nav2 navigation pipeline—from prerequisites and mapping through localization, depth-camera perception, and custom global planning.

---

## Stack Overview

- **Middleware / Distro:** ROS 2 Jazzy Jalisco
- **Simulator:** Gazebo Harmonic + `ros_gz_bridge`
- **Navigation:** Nav2 (`nav2_bringup`, `amcl`, `map_server`)
- **Mapping & State Estimation:** `slam_toolbox`, `robot_localization` (EKF)
- **Depth-to-Scan (Optional):** `pointcloud_to_laserscan`

---

## Navigation Flow

```text
Stage 0: Prerequisites (TF: odom -> base_footprint -> sensor, odom, /scan, /cmd_vel)
   │
   ▼
Stage 1: Map Generation (slam_toolbox  OR  world.sdf conversion -> .yaml + .pgm)
   │
   ▼
Stage 2: Localization (AMCL) & Nav2 Bringup (bringup_launch.py, slam:=False)
   │
   ▼
Stage 3: Depth Camera Migration (PointCloud2 -> /scan + VoxelLayer) [Optional]
   │
   ▼
Stage 4: Custom Global Planner (nav2_core::GlobalPlanner plugin) [Optional]  
   
```
Stage 3 (when replacing 2D LiDAR with a 3D depth camera) and Stage 4 (when plugging in a custom global planner)

---

## Guide Index

### [`navigation_prerequisites.md`](navigation_prerequisites) 

### [`SLAM_Map_Generation_Guide.md`](SLAM_Map_Generation_Guide) 

| Stage | File | Type | Summary |
| :--- | :--- | :--- | :--- |
| **0** | [`stage0_simulation_bridge_odometry.md`](stage0_simulation_bridge_odometry.md) | Required | Universal TF tree, odometry, sensor stream, and verification prerequisites before starting SLAM or Nav2. |
| **1** | [`stage1_slam_map_generation.md`](stage1_slam_map_generation.md) | Required | Generate `.yaml` and `.pgm` occupancy grid maps via `slam_toolbox` or direct `world.sdf` conversion. |
| **2** | [`stage2_localization_nav2_bringup.md`](stage2_localization_nav2_bringup.md) | Required | Launch `amcl`, `map_server`, and Nav2 (`bringup_launch.py` with `slam:=False`), set initial pose, and verify active nodes. |
| **Ref** | [`nav2param_sections_table.md`](nav2param_sections_table.md) | Reference | One-line summary of the 14 core sections inside `Nav2Param.yaml`. |
| **3** | [`stage3_depth_camera_migration.md`](stage3_depth_camera_migration.md) | Optional | Migrate from 2D LiDAR to a depth camera using `pointcloud_to_laserscan` and `VoxelLayer` tuning. |
| **4** | [`stage4_custom_global_planner.md`](stage4_custom_global_planner.md) | Optional | Implement and register a custom global planner plugin (e.g., `simple_astar_planner::AStarPlanner`). |

---

## Core Package Installation (Ubuntu 24.04 / ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-robot-localization \
  ros-jazzy-pointcloud-to-laserscan \
  ros-jazzy-tf2-tools \
  ros-jazzy-teleop-twist-keyboard
```

---

## Key Rules & Gotchas

- **Avoid TF conflicts:** Do not run `slam_toolbox` and `amcl` together—both broadcast `map` → `odom`. Pair `slam_toolbox` with `navigation_launch.py` (Stage 1), and use `bringup_launch.py` with `slam:=False` for localization on a saved map (Stage 2).
- **Single-owner transforms and topics:** Keep a single node broadcasting `odom` → `base_footprint` (typically `ekf_filter_node`) and a single publisher on `/scan` (`ros2 topic info /scan -v`).
- **Simulation time and velocity types:** Pass `use_sim_time: true` across nodes in Gazebo, and keep `geometry_msgs/msg/Twist` vs. `TwistStamped` aligned between the bridge and `enable_stamped_cmd_vel` in `Nav2Param.yaml`.
- **Float formatting in YAML:** Write double parameters with decimals (e.g., `1.0`, `5.0`, `10.0`) so Nav2 Jazzy parameter parsing succeeds cleanly.

---

## Adapting to Other Robots or Hardware

The stage order carries over as a general blueprint, with these parts typically swapped or re-tuned per platform:

- **Physical hardware:** Replace Gazebo and `ros_gz_bridge` with hardware sensor drivers, a motor/control interface (`ros2_control` or a microcontroller bridge), `use_sim_time: false`, and hardware safety/E-stop paths.
- **Different kinematics:** Swap planner, controller, and smoother plugins to match Ackermann, omnidirectional, or legged motion constraints.
- **Outdoor or warehouse rules:** Add GNSS fusion via `robot_localization` for open-field navigation, or costmap filter masks (`KeepoutFilter` / `SpeedFilter`) for virtual zones.
- **Platform parameters:** Re-tune footprint coordinates, velocity/acceleration limits, sensor topics/ranges, and frame IDs in `Nav2Param.yaml`.

---

## Official References

- [Nav2 Jazzy Quickstart](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/)
- [Nav2 Documentation](https://docs.nav2.org/)
- [Gazebo Releases & Support](https://gazebosim.org/docs/latest/releases/)