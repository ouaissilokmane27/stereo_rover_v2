#!/usr/bin/env python3
"""
simulation_vslam.launch.py — stereo_rover
==========================================
Simulation 100% stéréovision (PAS de LiDAR)

Lance :
  1.  robot_state_publisher   (URDF → /tf)
  2.  Gazebo                  (world configurable)
  3.  spawn_entity            (robot dans Gazebo)
  4.  ros2_control            (diff_drive_controller + joint_state_broadcaster)
  5.  stereo_image_proc       (rectification + disparité + nuage de points)
  6.  stereo_to_scan_node     (depth → LaserScan)
  7.  robot_localization      (EKF fusion)
  8.  RTAB-Map                (V-SLAM stéréo)
  9.  Nav2                    (navigation autonome)
  10. RViz2                   (visualisation)
  11. Teleop keyboard / joy   (commande manuelle)

Usage :
  ros2 launch stereo_rover simulation_vslam.launch.py
  ros2 launch stereo_rover simulation_vslam.launch.py world:=aws_warehouse.world
  ros2 launch stereo_rover simulation_vslam.launch.py mapping:=false
  ros2 launch stereo_rover simulation_vslam.launch.py use_nav2:=false use_teleop:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction,
    ExecuteProcess, RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution,
)
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode, ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    pkg      = get_package_share_directory("stereo_rover")
    pkg_gz   = get_package_share_directory("gazebo_ros")
    pkg_nav2 = get_package_share_directory("nav2_bringup")

    # ── Arguments ─────────────────────────────────────────────────────
    args = [
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("use_rviz",     default_value="true"),
        DeclareLaunchArgument("use_nav2",     default_value="true"),
        DeclareLaunchArgument("use_teleop",   default_value="true"),
        DeclareLaunchArgument("mapping",      default_value="true"),
        DeclareLaunchArgument("world",
            default_value=os.path.join(pkg, "worlds", "depot.world")),
        DeclareLaunchArgument("database_path",
            default_value=os.path.expanduser("~/.ros/rtabmap.db")),
        DeclareLaunchArgument("x_pose", default_value="-7.0"),
        DeclareLaunchArgument("y_pose", default_value="-7.0"),
        DeclareLaunchArgument("z_pose", default_value="0.08"),
        DeclareLaunchArgument("yaw",    default_value="0.785"),
    ]

    sim_time      = LaunchConfiguration("use_sim_time")
    use_rviz      = LaunchConfiguration("use_rviz")
    use_nav2      = LaunchConfiguration("use_nav2")
    use_teleop    = LaunchConfiguration("use_teleop")
    mapping       = LaunchConfiguration("mapping")
    world         = LaunchConfiguration("world")
    database_path = LaunchConfiguration("database_path")
    x   = LaunchConfiguration("x_pose")
    y   = LaunchConfiguration("y_pose")
    z   = LaunchConfiguration("z_pose")
    yaw = LaunchConfiguration("yaw")

    # ── URDF ──────────────────────────────────────────────────────────
    xacro_file = PathJoinSubstitution([
        FindPackageShare("stereo_rover"), "urdf", "robot.urdf.xacro"
    ])
    robot_desc = {
        "robot_description": ParameterValue(
            Command([FindExecutable(name="xacro"), " ", xacro_file]),
            value_type=str,
        )
    }

    # ── 1. robot_state_publisher ──────────────────────────────────────
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_desc, {"use_sim_time": sim_time}],
    )

    # ── 2. Gazebo ─────────────────────────────────────────────────────
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gz, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world": world,
            "verbose": "false",
            "pause": "false",
        }.items(),
    )

    # ── 3. Spawn robot ────────────────────────────────────────────────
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

    # ── 4. ros2_control — spawners ────────────────────────────────────
    jsb_spawner = TimerAction(
        period=4.0,
        actions=[Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager", "/controller_manager",
            ],
            output="screen",
        )],
    )

    ddc_spawner = TimerAction(
        period=5.0,
        actions=[Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "diff_drive_controller",
                "--controller-manager", "/controller_manager",
            ],
            output="screen",
        )],
    )

    # ── 5. stereo_image_proc ──────────────────────────────────────────
    stereo_ns = "/stereo_rover/stereo_camera"
    stereo_proc = TimerAction(
        period=6.0,
        actions=[ComposableNodeContainer(
            name="stereo_proc_container",
            namespace=stereo_ns,
            package="rclcpp_components",
            executable="component_container",
            composable_node_descriptions=[
                ComposableNode(
                    package="image_proc",
                    plugin="image_proc::RectifyNode",
                    name="rectify_left",
                    namespace=f"{stereo_ns}/left",
                    parameters=[{"use_sim_time": sim_time}],
                ),
                ComposableNode(
                    package="image_proc",
                    plugin="image_proc::RectifyNode",
                    name="rectify_right",
                    namespace=f"{stereo_ns}/right",
                    parameters=[{"use_sim_time": sim_time}],
                ),
                ComposableNode(
                    package="stereo_image_proc",
                    plugin="stereo_image_proc::DisparityNode",
                    name="disparity_node",
                    namespace=stereo_ns,
                    parameters=[{
                        "use_sim_time":            sim_time,
                        "stereo_algorithm":        1,
                        "min_disparity":           0,
                        "disparity_range":         64,
                        "correlation_window_size": 7,
                        "uniqueness_ratio":        15.0,
                        "speckle_size":            100,
                        "speckle_range":           4,
                    }],
                ),
                ComposableNode(
                    package="stereo_image_proc",
                    plugin="stereo_image_proc::PointCloudNode",
                    name="point_cloud_node",
                    namespace=stereo_ns,
                    parameters=[{
                        "use_sim_time":     sim_time,
                        "approximate_sync": True,
                        "queue_size":       5,
                    }],
                ),
            ],
            output="screen",
        )],
    )

    # ── 6. stereo_to_scan_node (depth → LaserScan) ────────────────────
    stereo_scan = TimerAction(
        period=7.0,
        actions=[Node(
            package="stereo_rover",
            executable="stereo_to_scan_node.py",
            name="stereo_to_scan_node",
            output="screen",
            parameters=[{
                "use_sim_time":       sim_time,
                "image_topic":        f"{stereo_ns}/depth/image_raw",
                "camera_info_topic":  f"{stereo_ns}/depth/camera_info",
                "scan_topic":         "/stereo_rover/scan",
                "range_min":          0.15,
                "range_max":          5.0,
                "scan_height_ratio":  0.5,
                "scan_height_pixels": 10,
                "frame_id":           "stereo_camera_optical_link",
            }],
        )],
    )

    # ── 7. robot_localization EKF ─────────────────────────────────────
    ekf_node = TimerAction(
        period=6.0,
        actions=[Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[
                os.path.join(pkg, "config", "ekf_params.yaml"),
                {"use_sim_time": sim_time},
            ],
            remappings=[
                ("odometry/filtered", "/stereo_rover/odom_filtered"),
            ],
        )],
    )

    # ── 8a. RTAB-Map — odométrie visuelle stéréo ─────────────────────
    rtabmap_odom = TimerAction(
        period=9.0,
        actions=[Node(
            package="rtabmap_odom",
            executable="stereo_odometry",
            name="stereo_odometry",
            output="screen",
            parameters=[{
                "use_sim_time":     sim_time,
                "frame_id":         "base_footprint",
                "odom_frame_id":    "odom",
                "publish_tf":       False,
                "approx_sync":      True,
                "queue_size":       10,
                "Vis/EstimationType": "1",
                "Vis/MaxDepth":     "8.0",
                "Vis/MinInliers":   "10",
                "Odom/Strategy":    "0",
                "Reg/Force3DoF":    "true",
                "Kp/MaxFeatures":   "500",
            }],
            remappings=[
                ("left/image_rect",  f"{stereo_ns}/left/image_rect"),
                ("right/image_rect", f"{stereo_ns}/right/image_rect"),
                ("left/camera_info",  f"{stereo_ns}/left/camera_info"),
                ("right/camera_info", f"{stereo_ns}/right/camera_info"),
                ("odom",              "/stereo_rover/visual_odom"),
            ],
        )],
    )

    # ── 8b. RTAB-Map — SLAM (mapping) ────────────────────────────────
    rtabmap_slam = TimerAction(
        period=11.0,
        actions=[Node(
            package="rtabmap_slam",
            executable="rtabmap",
            name="rtabmap",
            output="screen",
            parameters=[
                os.path.join(pkg, "config", "rtabmap_params.yaml"),
                {
                    "use_sim_time":  sim_time,
                    "database_path": database_path,
                },
            ],
            remappings=[
                ("left/image_rect",  f"{stereo_ns}/left/image_rect"),
                ("right/image_rect", f"{stereo_ns}/right/image_rect"),
                ("left/camera_info",  f"{stereo_ns}/left/camera_info"),
                ("right/camera_info", f"{stereo_ns}/right/camera_info"),
                ("odom",              "/stereo_rover/diff_drive_controller/odom"),
                ("map",               "/map"),
                ("cloud_map",         "/rtabmap/cloud_map"),
            ],
            arguments=["--delete_db_on_start"],
            condition=IfCondition(mapping),
        )],
    )

    # ── 8c. RTAB-Map — LOCALISATION (carte existante) ────────────────
    rtabmap_loc = TimerAction(
        period=11.0,
        actions=[Node(
            package="rtabmap_slam",
            executable="rtabmap",
            name="rtabmap",
            output="screen",
            parameters=[
                os.path.join(pkg, "config", "rtabmap_params.yaml"),
                {
                    "use_sim_time":            sim_time,
                    "database_path":           database_path,
                    "Mem/IncrementalMemory":   "false",
                    "Mem/InitWMWithAllNodes":  "true",
                },
            ],
            remappings=[
                ("left/image_rect",  f"{stereo_ns}/left/image_rect"),
                ("right/image_rect", f"{stereo_ns}/right/image_rect"),
                ("left/camera_info",  f"{stereo_ns}/left/camera_info"),
                ("right/camera_info", f"{stereo_ns}/right/camera_info"),
                ("odom",              "/stereo_rover/diff_drive_controller/odom"),
                ("map",               "/map"),
            ],
            condition=UnlessCondition(mapping),
        )],
    )

    # ── 9. Nav2 ───────────────────────────────────────────────────────
    nav2 = TimerAction(
        period=16.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_nav2, "launch", "navigation_launch.py")
            ),
            launch_arguments={
                "use_sim_time": sim_time,
                "params_file":  os.path.join(pkg, "config", "nav2_params.yaml"),
            }.items(),
        )],
        condition=IfCondition(use_nav2),
    )

    # ── 10. RViz2 ────────────────────────────────────────────────────
    rviz = TimerAction(
        period=8.0,
        actions=[Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", os.path.join(pkg, "rviz", "rtabmap_nav2.rviz")],
            parameters=[{"use_sim_time": sim_time}],
        )],
        condition=IfCondition(use_rviz),
    )

    # ── 11. Teleop clavier ────────────────────────────────────────────
    teleop = Node(
        package="teleop_twist_keyboard",
        executable="teleop_twist_keyboard",
        name="teleop_twist_keyboard",
        output="screen",
        prefix='xterm -fa "Monospace" -fs 12 '
               '-title "TELEOP  i=avant  k=stop  j/l=tourner  q/z=vitesse" -e',
        remappings=[
            ("cmd_vel", "/stereo_rover/diff_drive_controller/cmd_vel_unstamped"),
        ],
        parameters=[{"speed": 0.3, "turn": 0.6}],
        condition=IfCondition(use_teleop),
    )

    return LaunchDescription([
        *args,
        # Simulation
        rsp,
        gazebo,
        spawn,
        # Contrôle
        jsb_spawner,
        ddc_spawner,
        # Vision
        stereo_proc,
        stereo_scan,
        # Odom fusion
        ekf_node,
        # V-SLAM
        rtabmap_odom,
        rtabmap_slam,
        rtabmap_loc,
        # Navigation
        nav2,
        # Interface
        rviz,
        teleop,
    ])
