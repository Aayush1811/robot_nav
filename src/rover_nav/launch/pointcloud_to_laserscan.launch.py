from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'
        ),
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            output='screen',
            remappings=[
                ('cloud_in', '/camera/points'),
                ('scan', '/scan')
            ],
            parameters=[{
                'use_sim_time': use_sim_time,
                'target_frame': 'base_footprint',
                'transform_tolerance': 0.05,
                'min_height': 0.20,          # Raise to 0.15 if MarsYard slopes trigger false hits
                'max_height': 1.0,           # Captures obstacles up to 1.0 m above base_footprint
                'angle_min': -0.7592,        # -cam_hfov / 2 (-1.5184 / 2 = -43.5 deg)
                'angle_max': 0.7592,         # +cam_hfov / 2 (+1.5184 / 2 = +43.5 deg)
                'angle_increment': 0.0087,   # ~0.5 deg angular resolution (~175 beams across 87 deg)
                'scan_time': 0.0667,         # 1.0 / cam_update_rate (1 / 15 Hz)
                'range_min': 0.2,            # Matches cam_clip_near (0.195 m)
                'range_max': 10.0,           # Matches cam_clip_far (10.0 m)
                'use_inf': True,
                'inf_epsilon': 1.0
            }]
        )
    ])
