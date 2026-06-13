#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_stereo_rover = get_package_share_directory('stereo_rover')
    pkg_aws_warehouse = get_package_share_directory('aws_robomaker_small_warehouse_world')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # URDF processing
    xacro_file = os.path.join(pkg_stereo_rover, 'urdf', 'robot.urdf.xacro')
    robot_description_content = Command(['xacro ', xacro_file])

    # 1. Start Gazebo with AWS Small Warehouse
    gazebo_world = os.path.join(pkg_aws_warehouse, 'worlds', 'no_roof_small_warehouse', 'no_roof_small_warehouse.world')
    gazebo_models_path = os.path.join(pkg_aws_warehouse, 'models')
    
    # We must append our model path to the environment variable for Gazebo
    if 'GAZEBO_MODEL_PATH' in os.environ:
        os.environ['GAZEBO_MODEL_PATH'] += os.pathsep + gazebo_models_path
    else:
        os.environ['GAZEBO_MODEL_PATH'] = gazebo_models_path

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
        launch_arguments={'world': gazebo_world}.items()
    )

    # 2. Spawn Robot
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'stereo_rover', '-z', '0.5'],
        output='screen'
    )

    # 3. State Publishers
    from launch_ros.descriptions import ParameterValue
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': ParameterValue(robot_description_content, value_type=str), 'use_sim_time': use_sim_time}]
    )

    # 4. Joint State Broadcaster Spawner
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # 5. Diff Drive Controller Spawner
    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "--controller-manager", "/controller_manager"],
    )

    # 6. Robot Localization EKF (for fusing odom)
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(pkg_stereo_rover, 'config', 'ekf_params.yaml'),
            {'use_sim_time': use_sim_time}
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation time'),
        gazebo,
        robot_state_publisher,
        spawn_entity,
        joint_state_broadcaster_spawner,
        diff_drive_controller_spawner,
        ekf_node
    ])
