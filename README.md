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

### [`navigation_prerequisites.md`](navigation_prerequisites.md) 

### [`SLAM_Map_Generation_Guide.md`](SLAM_Map_Generation_Guide.md)

### [`localization_amcl_nav2_bringup.md`](localization_amcl_nav2_bringup.md) 

### [`camera_Integration_voxellayer_tuning.md`](camera_Integration_voxellayer_tuning.md) 

### [`nav2_custom_global_planner_guide.md`](nav2_custom_global_planner_guide.md) 

---

## Reference Architecture (Worked Example: MarsYard Rover)

end-to-end view of how all stages connect inside a running **ROS 2 Jazzy + Gazebo** simulation.
### [`MarsRover_Navigation.md`](MarsRover_Navigation.md)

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

## Adapting to Other Robots or Hardware

The stage order carries over as a general blueprint, with these parts typically swapped or re-tuned per platform:

- **Physical hardware:** Replace Gazebo and `ros_gz_bridge` with hardware sensor drivers, a motor/control interface (`ros2_control` or a microcontroller bridge), `use_sim_time: false`, and hardware safety/E-stop paths.
- **Different kinematics:** Swap planner, controller, and smoother plugins to match Ackermann, omnidirectional, or legged motion constraints.
- **Platform parameters:** Re-tune footprint coordinates, velocity/acceleration limits, sensor topics/ranges, and frame IDs in `Nav2Param.yaml`.

---

## Official References

- [Nav2 Jazzy Quickstart](https://docs.nav2.org/jazzy/getting_started/quickstart/quickstart/)
- [Nav2 Documentation](https://docs.nav2.org/)
- [Gazebo Releases & Support](https://gazebosim.org/docs/latest/releases/)