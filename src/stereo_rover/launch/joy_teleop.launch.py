#!/usr/bin/env python3
"""
joy_teleop.launch.py — Manette Bluetooth PS4/Xbox
===================================================
Lance joy_node + teleop_twist_joy pour contrôle manette.
Compatible PS4 (DualShock 4) et Xbox (via xpad/xone).

Usage :
  ros2 launch stereo_rover joy_teleop.launch.py
  ros2 launch stereo_rover joy_teleop.launch.py joy_config:=xbox
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/diff_drive_controller/cmd_vel_unstamped
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    joy_config_arg = DeclareLaunchArgument(
        'joy_config', default_value='ps4',
        description='ps4 ou xbox')
    joy_dev_arg = DeclareLaunchArgument(
        'joy_dev', default_value='/dev/input/js0',
        description='Device joystick')

    joy_config = LaunchConfiguration('joy_config')
    joy_dev    = LaunchConfiguration('joy_dev')

    # ── Joy node (lecture manette) ────────────────────────────────────
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{
            'device_name':       '',
            'device_id':         0,
            'deadzone':          0.08,
            'autorepeat_rate':   20.0,
            'coalesce_interval': 0.02,
        }],
    )

    # ── Teleop twist joy ──────────────────────────────────────────────
    # PS4 mapping :
    #   L stick vertical  = axis 1 → linéaire X
    #   R stick horizontal = axis 3 → angulaire Z (inverted for PS4 is standard)
    #   R1 (button 5)    = enable
    #   L1 (button 4)    = enable turbo
    #
    # Xbox mapping :
    #   L stick vertical  = axis 1
    #   R stick horizontal = axis 3
    #   RB (button 5)     = enable
    #   LB (button 4)     = enable turbo
    teleop_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy',
        output='screen',
        parameters=[{
            'require_enable_button': True,
            'enable_button':         5,    # R1 / RB
            'enable_turbo_button':   4,    # L1 / LB
            'axis_linear.x':        1,    # Stick gauche vertical
            'axis_angular.yaw':     3,    # Stick droit horizontal
            'scale_linear.x':       0.30, # Vitesse normale (m/s)
            'scale_angular.yaw':    0.80, # Rotation normale (rad/s)
            'scale_linear_turbo.x':     0.50,
            'scale_angular_turbo.yaw':  1.20,
        }],
        remappings=[
            ('cmd_vel', '/stereo_rover/diff_drive_controller/cmd_vel_unstamped'),
        ],
    )

    return LaunchDescription([
        joy_config_arg,
        joy_dev_arg,
        joy_node,
        teleop_node,
    ])
