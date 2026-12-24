# ROS 2 Jazzy Nav2

This document summarizes the complete architecture, localization pipeline, map lifecycle, and planning workflow for navigating the MarsYard rover in Gazebo using **ROS 2 Jazzy** and **Nav2**, including how a custom **A\*** global planner integrates into the system.

## 1. High-Level System Architecture

The navigation stack runs as **four connected pipelines**—each with one clear job:

* **Chain A (Local Motion):** Smooths wheel and IMU sensors into `odom → base_footprint`.
* **Chain B (Map & Localization):** Loads your saved map and aligns the rover to it via `map → odom`.
* **Chain C (Goal & Global Planning):** Turns a goal click into a full-yard path `/plan` *(global planner algorithms)*.
* **Chain D (Local Control & Motion):** Turns `/plan` into safe wheel speeds on `/cmd_vel` *(Local planner algorithms)*.

### Visual Diagram (Mermaid — renders on GitHub / VS Code)

```mermaid
flowchart TD
    %% Chain A
    subgraph A["A. Local Odometry (Smooth Local Motion)"]
        W["/wheel_odom + /imu/data<br/>(from ros_gz_bridge)"] --> EKF["ekf_filter_node"]
        EKF --> ODOM_F["/odometry/filtered"]
        EKF --> TF_OB["TF: odom → base_footprint"]
    end

    %% Chain B
    subgraph B["B. Saved Map & Global Localization"]
        FILES["marsyard_map.pgm + .yaml"] --> MS["map_server"]
        MS --> MAP["/map (OccupancyGrid)"]
        SCAN["/scan (LaserScan)<br/>LiDAR or converted depth camera"] --> AMCL["amcl"]
        INIT["/initialpose<br/>(2D Pose Estimate or YAML)"] --> AMCL
        MAP --> AMCL
        TF_OB --> AMCL
        AMCL --> TF_MO["TF: map → odom"]
    end

    %% Chain C
    subgraph C["C. Goal Dispatch & Global Planning (A* Lives Here)"]
        GOAL["RViz 'Nav2 Goal'"] -->|"/navigate_to_pose"| BT["bt_navigator<br/>(Behavior Tree)"]
        BT -->|"/compute_path_to_pose"| PS["planner_server<br/>• hosts global_costmap<br/>• runs A* plugin"]
        MAP --> PS
        SCAN --> PS
        TF_MO --> PS
        PS -->|"/plan (nav_msgs/Path)"| BT
    end

    %% Chain D
    subgraph D["D. Local Control, Safety & Wheels"]
        BT -->|"/follow_path"| CS["controller_server<br/>• hosts local_costmap<br/>• outputs /cmd_vel_nav"]
        SCAN --> CS
        CS -->|"/cmd_vel_nav"| VS["velocity_smoother"]
        VS -->|"/cmd_vel_smoothed"| CM["collision_monitor<br/>(optional safety check)"]
        SCAN --> CM
        CM -->|"/cmd_vel"| BR["ros_gz_bridge → Gazebo Wheels"]
    end
```

### Plain-Text Flow (if Mermaid does not render)

```text
CHAIN A — LOCAL ODOMETRY (smooth motion from sensors)
  /wheel_odom + /imu/data ──► [ekf_filter_node] ──► /odometry/filtered
                                                └──► TF: odom -> base_footprint

CHAIN B — MAP & GLOBAL LOCALIZATION (where the rover is on the map)
  marsyard_map.pgm + .yaml ──► [map_server] ──► /map (OccupancyGrid)
                                                  │
  /scan (LaserScan) ──────────────────────────────┼──► [amcl] ──► TF: map -> odom
  TF: odom -> base_footprint (from Chain A) ──────┤           └─► /amcl_pose, /particle_cloud
  /initialpose (2D Pose Estimate or YAML) ────────┘

CHAIN C — GOAL & GLOBAL PLANNING (your A* algorithm runs here)
  RViz "Nav2 Goal" ──► /navigate_to_pose ──► [bt_navigator]
                                                  │
                                      /compute_path_to_pose
                                                  ▼
                                           [planner_server]
                                             ├─ reads: /map + /scan -> global_costmap
                                             ├─ reads: TF (map -> odom -> base_footprint)
                                             └─ runs:  YOUR A* PLUGIN
                                                  │
                                        /plan (nav_msgs/Path)
                                                  ▼
                                            [bt_navigator]

CHAIN D — LOCAL CONTROL & WHEELS (turning /plan into motion)
  [bt_navigator] ──► /follow_path ──► [controller_server]   (uses /scan -> local_costmap)
                                              │
                                         /cmd_vel_nav
                                              ▼
                                      [velocity_smoother]
                                              │
                                       /cmd_vel_smoothed
                                              ▼
                                      [collision_monitor]   (if enabled; checks /scan)
                                              │
                                           /cmd_vel
                                              ▼
                                       [ros_gz_bridge] ──► Gazebo Rover Wheels
```


### Exact Connection Reference Table


| Chain | From | To | Interface (Topic / TF / Action) | Message / Action Type | Purpose |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **A** | `ros_gz_bridge` | `ekf_filter_node` | `/wheel_odom`, `/imu/data` | `nav_msgs/msg/Odometry`, `sensor_msgs/msg/Imu` | Raw wheel motion and IMU readings |
| **A** | `ekf_filter_node` | Nav2 / `amcl` | TF `odom -> base_footprint` *(plus `/odometry/filtered`)* | TF2 transform (`nav_msgs/msg/Odometry` on topic) | Smooth local pose estimate |
| **B** | `map_server` | `amcl`, `global_costmap` | `/map` | `nav_msgs/msg/OccupancyGrid` | Static MarsYard map from `.pgm` + `.yaml` |
| **B** | `ros_gz_bridge` *(or converter)* | `amcl`, costmaps, `collision_monitor` | `/scan` | `sensor_msgs/msg/LaserScan` | Live obstacle range readings |
| **B** | RViz / YAML | `amcl` | `/initialpose` *(or `initial_pose` param)* | `geometry_msgs/msg/PoseWithCovarianceStamped` | Starting pose guess on the map |
| **B** | `amcl` | TF tree / RViz | TF `map -> odom` *(plus `/amcl_pose`, `/particle_cloud`)* | TF2 transform | Drift correction pinning the rover to `/map` |
| **C** | RViz **Nav2 Goal** | `bt_navigator` | `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Sends target pose to the mission manager |
| **C** | `bt_navigator` | `planner_server` | `/compute_path_to_pose` | Nav2 action | Requests a global path using your A\* plugin |
| **C** | `planner_server` | `bt_navigator` / RViz | `/plan` | `nav_msgs/msg/Path` | Ordered route waypoints in the `map` frame |
| **D** | `bt_navigator` | `controller_server` | `/follow_path` | Nav2 action | Tracks `/plan` while dodging nearby obstacles |
| **D** | `controller_server` | `velocity_smoother` | `/cmd_vel_nav` | `geometry_msgs/msg/Twist` *(default in Jazzy)* | Raw target linear/angular speed |
| **D** | `velocity_smoother` | `collision_monitor` | `/cmd_vel_smoothed` | `geometry_msgs/msg/Twist` | Acceleration-limited velocity command |
| **D** | `collision_monitor` | `ros_gz_bridge` | `/cmd_vel` | `geometry_msgs/msg/Twist` | Final safety-gated velocity sent to Gazebo wheels |

## 2. Core Concepts & Exact Data Flow

### A. Local Localization (`ekf_filter_node`)

* **Inputs:** IMU data + wheel encoder odometry.
* **Outputs:**
  * `/odometry/filtered` (smoothed pose and velocity topic).
  * **TF `odom -> base_footprint`** (when `publish_tf: true`), which downstream Nav2 nodes read directly for local motion.
* **Limitation:** Wheel slip on rough terrain and IMU drift accumulate over time, so local odometry alone cannot keep the rover accurately pinned to the map over long runs.

### B. Static Map Generation (`map.yaml` + `map.pgm`)

Before navigation begins, you need a 2D static map of the environment. There are two common ways to create it:

1. **LiDAR + `slam_toolbox` (Recommended / Completed):** Drive the rover across the MarsYard while `slam_toolbox` builds `/map` and publishes `map -> odom` itself, then save and clean stray pixels (e.g., in GIMP without cropping, resizing, or rotating).
2. **Direct from Gazebo `.sdf`:** Use a script or Gazebo map-generator plugin to slice the 3D world geometry into grayscale pixels and generate matching YAML metadata (requires careful slice-height tuning on uneven terrain).

What each file stores:

* **`marsyard_map.pgm`:** Grayscale image of the yard (black = obstacles, white = free space, mid-gray = unknown).
* **`marsyard_map.yaml`:** Metadata that maps pixels to real-world coordinates (`image`, `mode`, `resolution`, `origin`, `negate`, `occupied_thresh`, `free_thresh`).

### C. Occupancy Grid (`/map`)

* `map.yaml` and `map.pgm` are **files on disk**, not an active ROS message.
* **`map_server`** reads both files, converts grayscale pixels into occupancy values (`-1` = unknown, `0` = free, `100` = occupied) using the YAML metadata, and publishes the resulting `nav_msgs/msg/OccupancyGrid` message on **`/map`**.
* It does **not** publish any TF frames.

### D. Map-Frame Localization (`amcl`)

`nav2_amcl` (Adaptive Monte Carlo Localization) is a particle filter whose primary job is to keep the rover anchored to `/map` by correcting odometry drift.

* **Inputs:**
  1. **`/map` (`OccupancyGrid`):** Published by `map_server`.
  2. **`LaserScan` (`/scan` or `/laser`):** Live 2D laser scan data. *(If using a depth camera instead of LiDAR, convert it first using `depthimage_to_laserscan` or `pointcloud_to_laserscan`.)*
  3. **TF Transforms:** Reads `odom -> base_footprint` (from `ekf_filter_node`) and `base_footprint -> sensor` from `/tf`—it does **not** subscribe to `/odometry/filtered` directly.
  4. **Initial Pose:** Provided once at startup via `initial_pose` (`set_initial_pose: true`) in YAML or RViz's **2D Pose Estimate** (`/initialpose`).
* **Outputs:**
  * **TF `map -> odom`** *(primary output)* — chains with `odom -> base_footprint` to give Nav2 `map -> base_footprint`.
  * `/amcl_pose` (estimated pose + covariance) and `/particle_cloud` (for RViz visualization).

> **Note on Mapping vs. Navigation:** Do **not** run `slam_toolbox` and `amcl` at the same time. Only **one** node may own the `map -> odom` transform at a time.

