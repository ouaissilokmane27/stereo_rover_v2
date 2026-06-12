#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg = get_package_share_directory("stereo_rover")
    
    # 1. Lancer la simulation VSLAM mais avec le monde "line_track.world"
    # et sans Nav2 ni Teleop (car le line follower va contrôler le robot)
    vslam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'simulation_vslam.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'world': os.path.join(pkg, 'worlds', 'line_track.world'),
            'use_nav2': 'false',
            'use_teleop': 'false',
            'mapping': 'false', # On peut désactiver le mapping si on veut juste suivre la ligne
            'x_pose': '0.0',    # On le place sur la ligne
            'y_pose': '2.0',
            'yaw': '0.0'        # Orienté vers +X, donc il va suivre la ligne y=2
        }.items()
    )
    
    # 2. Lancer le noeud de suivi de ligne (Line Follower)
    line_follower_node = Node(
        package='stereo_rover',
        executable='line_follower_node.py',
        name='line_follower_node',
        output='screen'
    )
    
    return LaunchDescription([
        vslam_launch,
        line_follower_node
    ])
