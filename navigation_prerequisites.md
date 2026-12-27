# Stage 0: Navigation Prerequisites (Universal Guide)

Before running SLAM or AMCL + Nav2, any ROS 2 robot (simulated or physical) must provide a valid **TF tree**, **odometry**, **sensor streams**, and **velocity command interface**.

## 1. Required TF Tree

The navigation stack relies on a single, unbroken transform chain. Before starting SLAM or AMCL, `view_frames` should show:

```text
odom  ──►  base_footprint (or base_link)  ──►  chassis links  ──►  sensor frames (lidar_link / camera_link)
```

* **`odom` → `base_footprint`:** Broadcast by **only one node** (commonly an EKF node such as `robot_localization` fusing wheel odometry and IMU, or directly from a single odometry source). Never allow two nodes to publish this transform at the same time.
* **Robot internal transforms:** Published by `robot_state_publisher` from your URDF/Xacro.
* **`map` frame:** Does **not** exist. It is added later by `slam_toolbox` or `amcl`.
* **Simulation time:** In Gazebo or any simulator, all nodes—including `robot_state_publisher`—must run with `use_sim_time: true`.


## 2. Verification

Run these checks while the robot or simulation is active:

```bash
# 1. Confirm clock (simulation only) and odometry are live
ros2 topic hz /clock
ros2 topic hz /odometry/filtered   # or /odom

# 2. Confirm LaserScan is live and has only ONE publisher
ros2 topic hz /scan
ros2 topic info /scan -v

# 3. Inspect the TF tree (confirm odom -> base_footprint -> sensor frame)
ros2 run tf2_tools view_frames
```