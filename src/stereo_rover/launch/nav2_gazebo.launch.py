#!/usr/bin/env python3
"""
nav2_gazebo.launch.py  –  stereo_rover Navigation Autonome
======================================================
Lance :
  1.  robot_state_publisher   (URDF → /tf)
  2.  Gazebo                  (dépôt warehouse)
  3.  spawn_entity            (robot dans Gazebo)
  4.  Nav2 Bringup            (Map Server + AMCL + Navigation, délai 8 s)
  5.  RViz2                   (nav2.rviz, délai 5 s)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    pkg      = get_package_share_directory("stereo_rover")
    pkg_gz   = get_package_share_directory("gazebo_ros")
    pkg_nav2 = get_package_share_directory("nav2_bringup")

    # ── Arguments ─────────────────────────────────────────────
    args = [
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("use_rviz",     default_value="true"),
        DeclareLaunchArgument("use_nav2",     default_value="true"),
        DeclareLaunchArgument("world",
            default_value=os.path.join(pkg, "worlds", "depot.world")),
        # Argument pointant vers ta carte sauvegardée
        DeclareLaunchArgument("map",
            default_value=os.path.join(pkg, "maps", "macartefinie.yaml")),
        
        # Position initiale du robot dans Gazebo
        DeclareLaunchArgument("x_pose", default_value="0.0"),
        DeclareLaunchArgument("y_pose", default_value="0.0"),
        DeclareLaunchArgument("z_pose", default_value="0.08"),
        DeclareLaunchArgument("yaw",    default_value="0.0"),
    ]

    sim_time   = LaunchConfiguration("use_sim_time")
    use_rviz   = LaunchConfiguration("use_rviz")
    use_nav2   = LaunchConfiguration("use_nav2")
    world      = LaunchConfiguration("world")
    map_file   = LaunchConfiguration("map")
    x = LaunchConfiguration("x_pose")
    y = LaunchConfiguration("y_pose")
    z = LaunchConfiguration("z_pose")
    yaw = LaunchConfiguration("yaw")

    # ── URDF ──────────────────────────────────────────────────
    xacro_file = PathJoinSubstitution([
        FindPackageShare("stereo_rover"), "urdf", "robot.urdf.xacro"
    ])
    robot_desc = {
        "robot_description": ParameterValue(
            Command([FindExecutable(name="xacro"), " ", xacro_file]),
            value_type=str,
        )
    }

    # ── 1. robot_state_publisher ───────────────────────────────
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_desc, {"use_sim_time": sim_time}],
    )

    # ── 2. Gazebo ──────────────────────────────────────────────
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gz, "launch", "gazebo.launch.py")
        ),
        launch_arguments={"world": world, "verbose": "false", "pause": "false"}.items(),
    )

    # ── 3. Spawn robot ─────────────────────────────────────────
    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_stereo_rover",
        output="screen",
        arguments=[
            "-topic", "/robot_description",
            "-entity", "stereo_rover",
            "-x", x, "-y", y, "-z", z, "-Y", yaw,
        ],
    )

    # ── 4. Nav2 Complet (Map Server + AMCL + Navigation) ───────
    nav2 = TimerAction(
        period=8.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_nav2, "launch", "bringup_launch.py")
            ),
            launch_arguments={
                "use_sim_time":      sim_time,
                "map":               map_file,
                "params_file":       os.path.join(pkg, "config", "nav2_params.yaml"),
            }.items(),
        )],
        condition=IfCondition(use_nav2),
    )

    # ── 5. RViz2 ──────────────────────────────────────────────
    rviz = TimerAction(
        period=5.0,
        actions=[Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", os.path.join(pkg, "rviz", "nav2.rviz")],
            parameters=[{"use_sim_time": sim_time}],
        )],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        *args,
        rsp,
        gazebo,
        spawn,
        nav2,
        rviz,
    ])
