# Localization (AMCL) & Nav2 Bringup (ROS 2 Jazzy)

## Prerequisites
- Saved map files from Stage 1 (e.g., `yard_map.yaml` and `yard_map.pgm`)
- **Stop `slam_toolbox` first** so it does not compete with `amcl` for the `map` -> `odom` transform
- Working `odom` -> `base_footprint` TF (from `wheel_odom_pub.py` + `ekf_filter_node`)
- `sensor_msgs/msg/LaserScan` published on `/scan` (either from a 2D LiDAR or from `pointcloud_to_laserscan_node` when using a depth camera)

---

### 1. Install Nav2 Packages
```bash
sudo apt update
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup
```

---

### 2. Configure `amcl` & Navigation Parameters (`Nav2Param.yaml`)

Make sure the `amcl` block matches your rover frames, `/scan` topic, and sensor range:

```yaml
amcl:
  ros__parameters:
    use_sim_time: true
    base_frame_id: "base_footprint"
    odom_frame_id: "odom"
    global_frame_id: "map"
    scan_topic: /scan
    robot_model_type: "nav2_amcl::DifferentialMotionModel"
    laser_min_range: -1.0     # -1.0 reads range_min/range_max directly from /scan
    laser_max_range: -1.0
    set_initial_pose: false   # Set true (and fill x/y/yaw below) to skip RViz2 manual click
    initial_pose:
      x: 0.0
      y: 0.0
      z: 0.0
      yaw: 1.5708             # Example for default MarsYard start:=S1 facing (0, 14)

```

## Navigation Sections in `Nav2Param.yaml`
| :--- | :--- |
| **`amcl`** | Localizes the rover on `/map` using `/scan` and broadcasts the `map` → `odom` transform. |
| **`bt_navigator`** | Coordinates `navigate_to_pose` and `navigate_through_poses` behavior trees using `/odometry/filtered`. |
| **`controller_server`** | Tracks the planned path at `10.0` Hz using `MPPIController` |
| **`local_costmap`** | Maintains `odom`-frame rolling window with `voxel_layer/obstacle_layer` and `inflation_layer`. |
| **`global_costmap`** | Maintains the `map`-frame planning costmap combining `static_layer`, `voxel_layer/obstacle_layer`, and `inflation_layer`. |
| **`map_server`** | Loads and serves the static map file passed through the `map:=` launch argument (`yaml_filename: ""`). |
| **`map_saver`** | Sets default map-saving thresholds (`0.25` free / `0.65` occupied) and `save_map_timeout: 5.0`. |
| **`planner_server`** | Computes global paths using global planner algorithm eg. `simple_astar_planner::AStarPlanner`|
| **`smoother_server`** | Refines planned paths using `nav2_smoother::SimpleSmoother`. |
| **`behavior_server`** | Executes recovery behaviors (`spin`, `backup`, `drive_on_heading`, `wait`). |
| **`waypoint_follower`** | Steps through multi-waypoint goals using `WaitAtWaypoint`|
| **`velocity_smoother`** | Smooths `OPEN_LOOP` velocity commands at `20.0` Hz within accel/decel limits. |
| **`collision_monitor`** | Filters `cmd_vel_smoothed` into `cmd_vel` using `/scan` against `PolygonStop` and `PolygonSlow`. |
| **`docking_server`** | Runs autonomous docking via `opennav_docking::SimpleChargingDock` at `50.0` Hz. |


---

### 3. Launch Nav2 Bringup
In this rover stack, `sim.launch.py` already includes `nav2_bringup/launch/bringup_launch.py`.

`bringup_launch.py` launches both of these files inside it:
- **Localization (`localization_launch.py`):** Launches `map_server` (reads `map.yaml` and publishes `/map`) and `amcl` (runs a 2D KLD-sampling particle filter on `/map` + `/scan` and broadcasts `map` -> `odom`).
- **Navigation (`navigation_launch.py`):** Launches the core task servers—`planner_server`, `controller_server`, `behavior_server`, `bt_navigator`, and lifecycle management (plus optional servers such as `smoother_server`, `velocity_smoother`, `collision_monitor`, `waypoint_follower`, and `docking_server` depending on `Nav2Param.yaml`)—so the rover can plan paths and drive to goals.

```python
actions.append(TimerAction(
    period=3.0,
    actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'slam': 'False',
                'map': '/path/to/yard_map.yaml',
                'params_file': '/path/to/Nav2Param.yaml',
                'use_sim_time': use_sim_time_str,
                'autostart': autostart,
                'use_composition': 'True',
            }.items(),
        ),
    ],
))
```


---

### 4. Set the Initial Pose in RViz2 (Required to Complete the TF Tree)
If `set_initial_pose: false`, AMCL typically waits for an initial pose before broadcasting `map` -> `odom` (which is why `global_costmap` logs `target_frame - frame does not exist` until you set it):

1. Click **2D Pose Estimate** in the RViz2 toolbar.
2. Click the rover's spawn point on the map and drag in the direction it faces.
3. Confirm the particle cloud clusters around the rover and tightens as it moves.

---

### 5. Verify Everything Is Active Before Sending Goals
```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 run tf2_tools view_frames
```
- All lifecycle nodes should report `active [3]`.
- `view_frames` should show one connected chain: `map` -> `odom` -> `base_footprint` -> sensor frame.

---

### 6. Send a Navigation Goal
In RViz2, click **Nav2 Goal** (or **Navigation2 Goal**), choose a target pose on the map, and verify `/plan` appears in the global costmap and the rover drives to the goal while avoiding obstacles.

---

### 7. Optional: Set Initial Pose & Send Goals Using a Custom Python Script
Instead of clicking **2D Pose Estimate** and **Nav2 Goal** in RViz2, you can write a custom Python node (for example, using `nav2_simple_commander`'s `BasicNavigator` or publishing to `/initialpose` and calling the `/navigate_to_pose` action) to automate initialization and goal sending:

```python
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator

def main():
    rclpy.init()
    navigator = BasicNavigator()

    # 1. Set initial pose (replaces RViz2 "2D Pose Estimate")
    initial_pose = PoseStamped()
    initial_pose.header.frame_id = 'map'
    initial_pose.header.stamp = navigator.get_clock().now().to_msg()
    initial_pose.pose.position.x = 0.0
    initial_pose.pose.position.y = 0.0
    initial_pose.pose.orientation.z = 0.7071   # ~90 deg yaw (1.5708 rad)
    initial_pose.pose.orientation.w = 0.7071
    navigator.setInitialPose(initial_pose)

    # Wait until Nav2 is active and ready
    navigator.waitUntilNav2Active()

    # 2. Send a navigation goal (replaces RViz2 "Nav2 Goal")
    goal_pose = PoseStamped()
    goal_pose.header.frame_id = 'map'
    goal_pose.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose.pose.position.x = 2.0
    goal_pose.pose.position.y = 2.0
    goal_pose.pose.orientation.w = 1.0
    navigator.goToPose(goal_pose)

    while not navigator.isTaskComplete():
        pass

    rclpy.shutdown()

if __name__ == '__main__':
    main()
```
