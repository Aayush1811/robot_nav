# Depth Camera & `VoxelLayer` Tuning (ROS 2 Jazzy)

This stage explains how to replace a 2D LiDAR with a 3D depth camera (such as an Intel RealSense D435) in a ROS 2 Jazzy + Gazebo Harmonic Nav2 stack.

---

## 1. Pipeline Overview

A raw 3D `PointCloud2` stream cannot plug directly into 2D localization or safety nodes. Split it into two paths:

```text
/camera/points (PointCloud2)
   ├──► pointcloud_to_laserscan_node ──► /scan (LaserScan)
   │                                       ├──► amcl (localization)
   │                                       ├──► collision_monitor (safety stop/slow)
   │                                       └──► slam_toolbox (optional mapping)
   │
   └──► VoxelLayer (in local_costmap & global_costmap)
           └──► 3D obstacle marking & raytrace clearing
```

---

## 2. Sensor Bridge & Frame Alignment (`ros_gz_bridge`)

Remove the old 2D LiDAR bridge entry so `/scan` has **only one publisher**, then bridge the depth camera point cloud:

```yaml
- ros_topic_name: "/camera/points"
  gz_topic_name: "camera/points"      # Must match your Gazebo sensor topic
  ros_type_name: "sensor_msgs/msg/PointCloud2"
  gz_type_name: "gz.msgs.PointCloudPacked"
  direction: GZ_TO_ROS
```

### Frame Alignment Checks
- Set `<gz_frame_id>` in your SDF/Xacro to match your camera link (e.g., `camera_link`)
- `rgbd_camera` sensors can have an optical-vs-link frame convention mismatch. Always inspect `/camera/points` visually against the URDF/TF axes in RViz2 on a flat world before tuning costmaps.

---

## 3. Converting 3D Points to 2D Scans (`pointcloud_to_laserscan`)

### Install
```bash
sudo apt install ros-jazzy-pointcloud-to-laserscan
```  

### Key Remappings & Parameters
Run `pointcloud_to_laserscan_node` with `cloud_in` remapped to `ros topic name for camara in bridge` and and scan remapped to `/scan`:

```yaml
pointcloud_to_laserscan:
  ros__parameters:
    use_sim_time: true
    target_frame: base_footprint      # Transform into ground frame before slicing
    transform_tolerance: 0.1
    min_height: 0.10                  # Exclude floor returns below this height (m)
    max_height: 1.50                  # Exclude high overhangs above this height (m)
    angle_min: -0.75                  # Match camera horizontal FOV (radians)
    angle_max: 0.75
    angle_increment: 0.0087
    scan_time: 0.1
    range_min: 0.25                   # Clip near-body noise
    range_max: 6.0                    # Clip unreliable far-field depth points
    use_inf: true                     # Encode empty rays as +inf
    queue_size: 10
```



---

## 4. Tuning `VoxelLayer` in `Nav2Param.yaml`

Use `nav2_costmap_2d::VoxelLayer` instead of a 2D `ObstacleLayer` when feeding 3D point clouds directly into `local_costmap` and `global_costmap`.



---

## 5. Verification

### Verification Checklist
```bash
# 1. Verify raw depth cloud and frame_id
ros2 topic hz /camera/points
ros2 topic echo /camera/points --once --field header

# 2. Verify /scan has exactly ONE publisher (no leftover LiDAR bridge)
ros2 topic info /scan -v
ros2 topic hz /scan   # Run while RViz2, amcl, or Nav2 is subscribed
```
- **Flat-world test:** In RViz2, confirm `/camera/points` and `/scan` align with the physical walls/obstacles.
- **Mark & clear test:** Place a temporary box in front of the robot, verify it appears in `local_costmap` and `global_costmap`, then remove it and verify it clears.

