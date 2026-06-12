#!/usr/bin/env python3
"""
real_robot.launch.py — stereo_rover sur RPi 4B
================================================
Robot réel avec ESP32-CAM × 2 + Arduino Nano.
PAS de Gazebo — tout est physique.

Usage :
  ros2 launch stereo_rover real_robot.launch.py
  ros2 launch stereo_rover real_robot.launch.py mapping:=false
  ros2 launch stereo_rover real_robot.launch.py \
      left_url:='http://192.168.1.100/capture' \
      right_url:='http://192.168.1.101/capture'
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    pkg      = get_package_share_directory("stereo_rover")
    pkg_nav2 = get_package_share_directory("nav2_bringup")

    # ── Arguments ─────────────────────────────────────────────────────
    args = [
        DeclareLaunchArgument("use_rviz",  default_value="false",
            description="Activer RViz (false sur RPi headless)"),
        DeclareLaunchArgument("use_nav2",  default_value="true"),
        DeclareLaunchArgument("mapping",   default_value="true"),
        DeclareLaunchArgument("left_url",
            default_value="http://10.36.190.240:81/stream"),
        DeclareLaunchArgument("right_url",
            default_value="http://10.36.190.55:81/stream"),
        DeclareLaunchArgument("database_path",
            default_value=os.path.expanduser("~/.ros/rtabmap_rover.db")),
    ]

    use_rviz      = LaunchConfiguration("use_rviz")
    use_nav2      = LaunchConfiguration("use_nav2")
    mapping       = LaunchConfiguration("mapping")
    left_url      = LaunchConfiguration("left_url")
    right_url     = LaunchConfiguration("right_url")
    database_path = LaunchConfiguration("database_path")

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
            ("disparity",         "/stereo_rover/stereo_camera/disparity"),
        ],
    )

    # ── 2.5 ros2_control (Controller Manager + Spawners) ──────────────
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

    # ── 3. stereo_to_scan_node (depth → LaserScan) ────────────────────
    stereo_scan = TimerAction(
        period=3.0,
        actions=[Node(
            package="stereo_rover",
            executable="stereo_to_scan_node.py",
            name="stereo_to_scan_node",
            output="screen",
            parameters=[{
                "use_sim_time":       False,
                "image_topic":        "/stereo_rover/stereo_camera/depth/image_raw",
                "camera_info_topic":  "/stereo_rover/stereo_camera/depth/camera_info",
                "scan_topic":         "/stereo_rover/scan",
                "range_min":          0.15,
                "range_max":          5.0,
                "scan_height_ratio":  0.5,
                "scan_height_pixels": 10,
                "frame_id":           "stereo_camera_optical_link",
            }],
        )],
    )

    # ── 4. robot_localization EKF ─────────────────────────────────────
    ekf_node = TimerAction(
        period=2.0,
        actions=[Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[
                os.path.join(pkg, "config", "ekf_params.yaml"),
                {"use_sim_time": False},
            ],
            remappings=[
                ("odometry/filtered", "/stereo_rover/odom_filtered"),
            ],
        )],
    )

    # ── 5. RTAB-Map odométrie visuelle ────────────────────────────────
    rtabmap_odom = TimerAction(
        period=5.0,
        actions=[Node(
            package="rtabmap_odom",
            executable="stereo_odometry",
            name="stereo_odometry",
            output="screen",
            parameters=[{
                "use_sim_time":       False,
                "frame_id":           "base_footprint",
                "odom_frame_id":      "odom",
                "publish_tf":         False,
                "approx_sync":        True,
                "queue_size":         10,
                "Vis/EstimationType": "1",
                "Vis/MaxDepth":       "5.0",
                "Vis/MinInliers":     "8",
                "Odom/Strategy":      "0",
                "Reg/Force3DoF":      "true",
                "Kp/MaxFeatures":     "400",
            }],
            remappings=[
                ("left/image_rect",  "/stereo_rover/stereo_camera/left/image_raw"),
                ("right/image_rect", "/stereo_rover/stereo_camera/right/image_raw"),
                ("left/camera_info",  "/stereo_rover/stereo_camera/left/camera_info"),
                ("right/camera_info", "/stereo_rover/stereo_camera/right/camera_info"),
                ("odom",              "/stereo_rover/visual_odom"),
            ],
        )],
    )

    # ── 6. RTAB-Map SLAM (mapping) ────────────────────────────────────
    rtabmap_slam = TimerAction(
        period=7.0,
        actions=[Node(
            package="rtabmap_slam",
            executable="rtabmap",
            name="rtabmap",
            output="screen",
            parameters=[
                os.path.join(pkg, "config", "rtabmap_params.yaml"),
                {
                    "use_sim_time":  False,
                    "database_path": database_path,
                },
            ],
            remappings=[
                ("left/image_rect",  "/stereo_rover/stereo_camera/left/image_raw"),
                ("right/image_rect", "/stereo_rover/stereo_camera/right/image_raw"),
                ("left/camera_info",  "/stereo_rover/stereo_camera/left/camera_info"),
                ("right/camera_info", "/stereo_rover/stereo_camera/right/camera_info"),
                ("odom",              "/stereo_rover/odom_filtered"),
                ("map",               "/map"),
            ],
            arguments=["--delete_db_on_start"],
            condition=IfCondition(mapping),
        )],
    )

    # ── 7. RTAB-Map localisation ──────────────────────────────────────
    rtabmap_loc = TimerAction(
        period=7.0,
        actions=[Node(
            package="rtabmap_slam",
            executable="rtabmap",
            name="rtabmap",
            output="screen",
            parameters=[
                os.path.join(pkg, "config", "rtabmap_params.yaml"),
                {
                    "use_sim_time":           False,
                    "database_path":          database_path,
                    "Mem/IncrementalMemory":  "false",
                    "Mem/InitWMWithAllNodes": "true",
                },
            ],
            remappings=[
                ("left/image_rect",  "/stereo_rover/stereo_camera/left/image_raw"),
                ("right/image_rect", "/stereo_rover/stereo_camera/right/image_raw"),
                ("left/camera_info",  "/stereo_rover/stereo_camera/left/camera_info"),
                ("right/camera_info", "/stereo_rover/stereo_camera/right/camera_info"),
                ("odom",              "/stereo_rover/odom_filtered"),
                ("map",               "/map"),
            ],
            condition=UnlessCondition(mapping),
        )],
    )

    # ── 8. Nav2 ───────────────────────────────────────────────────────
    nav2 = TimerAction(
        period=12.0,
        actions=[Node(
            package="nav2_bringup",
            executable="bringup_launch.py",
            output="screen",
        )],
        condition=IfCondition(use_nav2),
    )

    # ── 9. Object tracker ─────────────────────────────────────────────
    tracker = TimerAction(
        period=4.0,
        actions=[Node(
            package="stereo_rover",
            executable="object_tracker_node.py",
            name="object_tracker",
            output="screen",
            parameters=[{
                "mode":           "avoid",
                "enabled":        True,
                "obstacle_dist":  0.5,
                "linear_speed":   0.12,
                "angular_speed":  0.4,
            }],
        )],
    )

    # ── 10. RViz (optionnel) ──────────────────────────────────────────
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(pkg, "rviz", "rtabmap_nav2.rviz")],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        *args,
        rsp,
        stereo_node,
        stereo_scan,
        ekf_node,
        rtabmap_odom,
        rtabmap_slam,
        rtabmap_loc,
        tracker,
        controller_manager,
        jsb_spawner,
        ddc_spawner,
        rviz,
    ])
