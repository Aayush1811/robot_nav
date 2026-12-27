# SLAM & Map Generation Guide (ROS 2 Jazzy + Gazebo Harmonic)

## Prerequisites
- Working robot TF tree: `odom` -> `base_footprint` -> sensor frame (`lidar_link` or `camera_link`)
- Working odometry publishing `/odom` or `/odometry/filtered` and broadcasting `odom` -> `base_footprint`
- `LaserScan` (`sensor_msgs/msg/LaserScan`) published on `/scan`
- **Important:** Do **not** run `amcl` (e.g., `nav2_bringup/bringup_launch.py` with `slam:=False`) at the same time as `slam_toolbox`, because both try to broadcast the `map` -> `odom` transform.

---

## Option 1: Online Mapping with `slam_toolbox`

### 1. Install Required Packages
```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-teleop-twist-keyboard
```

### 2. Publish `LaserScan` on `/scan`
`slam_toolbox` listens on `/scan` (`sensor_msgs/msg/LaserScan`) by default.

- **If using a 2D LiDAR in Gazebo (`sensor_bridge.yaml`):**
  ```yaml
  # ==============================================================================
  # Lidar bridge
  # ==============================================================================
  - ros_topic_name: "/scan"          # Remap from /lidar/scan to match slam_toolbox default
    gz_topic_name: "/lidar/scan"     # Must match the Gazebo sensor topic
    ros_type_name: "sensor_msgs/msg/LaserScan"
    gz_type_name: "gz.msgs.LaserScan"
    direction: GZ_TO_ROS
  ```
  *(If you keep `ros_topic_name: "/lidar/scan"`, pass a custom `slam_params_file` to `slam_toolbox` with `scan_topic: /lidar/scan`.)*

- **If using a Depth Camera (no LiDAR):**
  Run `pointcloud_to_laserscan_node` (with `use_sim_time:=true`) remapping `cloud_in` to `/camera/points` and `scan` to `/scan`.

### 3. Launch Robot, Gazebo World, Bridge & Odometry
Launch Gazebo, `robot_state_publisher`, `ros_gz_bridge`, wheel odometry/EKF, and RViz2:
```bash
ros2 launch rover_gazebo sim.launch.py
```
> **Note:** When mapping, disable/comment out `nav2_bringup/bringup_launch.py` (`slam: 'False'`) inside `sim.launch.py` so `amcl` and `map_server` do not conflict with `slam_toolbox`.

Quick check in a second terminal:
```bash
ros2 topic hz /scan
ros2 run tf2_tools view_frames
```

### 4. Start `slam_toolbox` (Online Async)
```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=True
```
*(If your frames or topic differ from the defaults `map`, `odom`, `base_footprint`, and `/scan`, pass `slam_params_file:=/path/to/mapper_params_online_async.yaml`.)*

### 5. Configure RViz2 (Live Monitoring)
Set **Global Options -> Fixed Frame** to `map`, then add:
- **Map**: Topic `/map` (set **Durability Policy** to `Transient Local`)
- **LaserScan**: Topic `/scan` (set Size to ~`0.05`–`0.1` m for visibility)
- **TF** *(optional)*: Verify `map` -> `odom` -> `base_footprint` -> sensor frame
- **RobotModel** *(optional)*: Verify the rover aligns with mapped obstacles

### 6. (Optional) Start Nav2 Navigation Stack
Only needed if you want to send autonomous Nav2 goals while building the map (skip if driving manually with keyboard/gamepad):
```bash
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=True params_file:=/path/to/AStarPlanner.yaml
```
*(This starts planners/controllers without `amcl` or `map_server`.)*

### 7. Drive the Rover to Build the Map
Drive slowly—especially when turning—so the sensor captures walls/obstacles clearly and closes loops:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Wait until the map in RViz2 looks complete and aligned with the Gazebo world.

### 8. Save the Map (`.yaml` + `.pgm`)
Create the output folder first, then run `map_saver_cli`:
```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map --ros-args -p use_sim_time:=true
```
This saves:
- `~/maps/my_map.yaml` (map metadata: resolution, origin, thresholds, image filename)
- `~/maps/my_map.pgm` (2D grayscale occupancy grid)

*(Optional: to save the full SLAM pose graph for resuming mapping later, call `/slam_toolbox/serialize_map`.)*

---

## Option 2: Direct Map Generation from `world.sdf`

If you already have a Gazebo `world.sdf` file, you can convert the 3D world geometry directly into a 2D occupancy grid (`.yaml` + `.pgm`) without running SLAM or driving the rover.

- **Tool used:** `<CONFIRM EXACT PACKAGE / REPO NAME — e.g., custom script or SDF-to-map generator>`
- **Command used:** `<INSERT EXACT COMMAND>`
- **Outputs:** `map.yaml` and `map.pgm`
- **Pros:** No wheel-slip/odometry drift, fast generation, exact alignment with the Gazebo world coordinates.
- **Caveats to check:**
  - Verify the height slice (`z_min` / `z_max`) on sloped terrain (like the MarsYard, where elevation varies across start points) so hills are not marked as solid walls and low rocks in dips are not missed.
  - Verify `resolution`, `origin`, `occupied_thresh`, `free_thresh`, and `image` inside the generated `.yaml` match your Nav2 map server settings.