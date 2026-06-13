#!/usr/bin/env python3
"""
real_robot.launch.py — stereo_rover sur RPi 4B
================================================
Robot réel avec ESP32-CAM × 2 + Arduino Nano.
Ce fichier est la BASE MATÉRIELLE (Hardware Core).
Il ne lance ni SLAM, ni IA, ni Navigation.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = get_package_share_directory("stereo_rover")

    # ── Arguments ─────────────────────────────────────────────────────
    args = [
        DeclareLaunchArgument("left_url", default_value="http://10.36.190.240:81/stream"),
        DeclareLaunchArgument("right_url", default_value="http://10.36.190.55:81/stream"),
    ]

    left_url = LaunchConfiguration("left_url")
    right_url = LaunchConfiguration("right_url")

    # ── URDF ──────────────────────────────────────────────────────────
    xacro_file = PathJoinSubstitution([
        FindPackageShare("stereo_rover"), "urdf", "robot.urdf.xacro"
    ])
    robot_desc = {
        "robot_description": ParameterValue(
            Command([FindExecutable(name="xacro"), " ", xacro_file, " use_sim:=false"]),
            value_type=str,
        )
    }

    # ── 1. robot_state_publisher ──────────────────────────────────────
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_desc, {"use_sim_time": False}],
    )

    # ── 2. Nœud stéréo ESP32-CAM ─────────────────────────────────────
    stereo_node = Node(
        package="stereo_esp32",
        executable="stereo_node",
        name="stereo_esp32_node",
        output="screen",
        parameters=[{
            "left_url":   left_url,
            "right_url":  right_url,
            "baseline":   0.0791,
            "fps":        10.0,
            "use_wls":    True,
            "frame_left":  "cam_left_optical_link",
            "frame_right": "cam_right_optical_link",
        }],
        remappings=[
            ("left/image_raw",   "/stereo_rover/stereo_camera/left/image_raw"),
            ("right/image_raw",  "/stereo_rover/stereo_camera/right/image_raw"),
            ("left/camera_info",  "/stereo_rover/stereo_camera/left/camera_info"),
            ("right/camera_info", "/stereo_rover/stereo_camera/right/camera_info"),
            ("depth",             "/stereo_rover/stereo_camera/depth/image_raw"),
            ("depth/camera_info", "/stereo_rover/stereo_camera/depth/camera_info"),
            ("points2",           "/stereo_rover/stereo_camera/depth/points"),
        ],
    )

    # ── 3. ros2_control (Controller Manager + Spawners) ──────────────
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_desc, os.path.join(pkg, "config", "ros2_controllers.yaml")],
        output="screen",
    )

    jsb_spawner = TimerAction(
        period=3.0,
        actions=[Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        )],
    )

    ddc_spawner = TimerAction(
        period=4.0,
        actions=[Node(
            package="controller_manager",
            executable="spawner",
            arguments=["diff_drive_controller", "--controller-manager", "/controller_manager"],
        )],
    )

    # ── 4. robot_localization EKF ─────────────────────────────────────
    ekf_node = TimerAction(
        period=5.0,
        actions=[Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[
                os.path.join(pkg, "config", "ekf_params.yaml"),
                {"use_sim_time": False},
            ],
            # EKF va publier odom -> base_footprint directement
        )],
    )

    return LaunchDescription([
        *args,
        rsp,
        stereo_node,
        controller_manager,
        jsb_spawner,
        ddc_spawner,
        ekf_node,
    ])
