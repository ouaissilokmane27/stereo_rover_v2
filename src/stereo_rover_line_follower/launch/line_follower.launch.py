#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Placeholder for line follower node
    
    # RViz Node
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
    )

    return LaunchDescription([
        # Node(
        #     package='stereo_rover_line_follower',
        #     executable='follower_node',
        #     name='line_follower'
        # )
        rviz
    ])
