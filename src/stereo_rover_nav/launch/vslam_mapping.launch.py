#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # RTAB-Map Node
    rtabmap_args = ['--delete_db_on_start']

    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'frame_id': 'base_footprint',
            'subscribe_stereo': True,
            'subscribe_depth': False,
            'approx_sync': True,
            'queue_size': 20,
        }],
        remappings=[
            ('left/image_rect', '/stereo_rover/stereo_camera/left/image_raw'),
            ('left/camera_info', '/stereo_rover/stereo_camera/left/camera_info'),
            ('right/image_rect', '/stereo_rover/stereo_camera/right/image_raw'),
            ('right/camera_info', '/stereo_rover/stereo_camera/right/camera_info'),
            ('odom', '/stereo_rover/diff_drive_controller/odom'),
        ],
        arguments=rtabmap_args
    )

    # For simulation, we might use depth instead of stereo
    # To use depth, we would set subscribe_depth=True and remap depth topics

    # RViz Node
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        # arguments=['-d', os.path.join(get_package_share_directory('stereo_rover_nav'), 'rviz', 'vslam.rviz')]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', description='Use simulation time if true'),
        rtabmap,
        rviz
    ])
