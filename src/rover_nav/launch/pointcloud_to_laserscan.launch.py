from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            remappings=[
                ('cloud_in', '/camera/points'),  # <-- Replace with your exact PointCloud2 topic
                ('scan', '/scan')                            # <-- Outputs directly to /scan for AMCL
            ],
            parameters=[{
                'target_frame': 'base_footprint',                 # <-- Must match your robot's base frame in URDF
                'transform_tolerance': 0.05,
                'min_height': 0.05,                          # <-- Ignores floor points (5 cm above base_link)
                'max_height': 1.0,                           # <-- Captures obstacles up to 1 m high
                'angle_min': -0.7854,                        # <-- -45 deg (matches ~90 deg RealSense FOV)
                'angle_max': 0.7854,                         # <-- +45 deg
                'angle_increment': 0.0087,                   # <-- ~0.5 deg resolution
                'scan_time': 0.0333,                         # <-- Matches 30 Hz camera frame rate
                'range_min': 0.2,                            # <-- RealSense minimum depth range
                'range_max': 3.5,                            # <-- Reliable RealSense max range
                'use_inf': True,
                'inf_epsilon': 1.0
            }]
        )
    ])
