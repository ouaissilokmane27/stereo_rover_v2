#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Placeholder for object tracking AI node
    
    # RViz Node
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
    )

    return LaunchDescription([
        # Node(
        #     package='stereo_rover_vision',
        #     executable='tracker_node',
        #     name='object_tracker'
        # )
        rviz
    ])
