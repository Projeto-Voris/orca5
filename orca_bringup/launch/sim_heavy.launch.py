#!/usr/bin/env python3

# MIT License
# Copyright (c) 2022 Clyde McQueen
# (license text unchanged from the original file)

"""
Launch a simulation.

Includes Gazebo, ArduSub, RViz, mavros, all ROS nodes.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    orca_bringup_dir = get_package_share_directory('orca_bringup')
    voris_bringup_dir = get_package_share_directory('voris_bringup')

    ardusub_params_file = os.path.join(orca_bringup_dir, 'cfg', 'sub_heavy.parm')
    mavros_params_file = os.path.join(orca_bringup_dir, 'param', 'sim_mavros_params.yaml')
    rviz_file = os.path.join(orca_bringup_dir, 'rviz', 'sim_heavy.rviz')
    world_file = os.path.join(orca_bringup_dir, 'worlds', 'inpetu_heavy.world')

    # FIX: these paths pointed to /home/daniel (another user). Now they come from
    # the installed package / the current user's home, and can be overridden by argument.
    default_settings_file = os.path.join(orca_bringup_dir, 'cfg', 'sim.yaml')
    default_voc_file = os.path.expanduser(
        '~/workspace/ros2_ws/src/orbslam3_ros2/orbslam3_ros2/vocabulary/ORBvoc.txt')

    return LaunchDescription([
        DeclareLaunchArgument('ardusub', default_value='True', description='Launch ArduSUB with SIM_JSON?'),
        DeclareLaunchArgument('gzclient', default_value='True', description='Launch Gazebo UI?'),
        DeclareLaunchArgument('mavros', default_value='True', description='Launch mavros?'),
        DeclareLaunchArgument('rviz', default_value='True', description='Launch rviz?'),
        DeclareLaunchArgument('passive', default_value='True', description='Launch Passive stereo process'),
        DeclareLaunchArgument('slam', default_value='True', description='Enable SLAM in passive stereo process?'),
        DeclareLaunchArgument('disparity', default_value='True', description='Enable disparity in passive stereo process?'),
        DeclareLaunchArgument('settings_file', default_value=default_settings_file,
                              description='ORB-SLAM3 settings file'),
        DeclareLaunchArgument('voc_file', default_value=default_voc_file,
                              description='ORB-SLAM3 vocabulary file'),
        DeclareLaunchArgument(
            'gazebo_bridge_file',
            default_value=PathJoinSubstitution([FindPackageShare('orca_bringup'), 'cfg', 'gzbridge_config.yaml']),
            description='Caminho para o arquivo de configuração do Gazebo Bridge'),

        # Launch rviz
        ExecuteProcess(
            cmd=['rviz2', '-d', rviz_file],
            output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),

        # ArduSub (waits for the JSON sensor stream from Gazebo)
        ExecuteProcess(
            cmd=['ardusub', '-w', '-M', 'JSON', '--defaults', ardusub_params_file,
                 '-I0', '--home', '-27.430278, -48.443520, 0.0, 0'],
            output='screen',
            condition=IfCondition(LaunchConfiguration('ardusub')),
        ),

        # FIX: removed the stray '3' (it was read as an extra argument, not a world).
        # Gazebo Sim with GUI. gz must be on the $PATH and libArduPilotPlugin.so
        # on GZ_SIM_SYSTEM_PLUGIN_PATH.
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', world_file],
            output='screen',
            condition=IfCondition(LaunchConfiguration('gzclient')),
        ),

        # Gazebo Sim, server only (no GUI)
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', '-s', world_file],
            output='screen',
            condition=UnlessCondition(LaunchConfiguration('gzclient')),
        ),

        # The ros_gz_bridge blocks stay removed: the Passive launch below already
        # receives gazebo_bridge_file and starts the bridge. Enabling a second one
        # here would publish every topic twice.

        # Translate messages MAV <-> ROS
        Node(
            package='mavros',
            executable='mavros_node',
            output='screen',
            parameters=[mavros_params_file],
            condition=IfCondition(LaunchConfiguration('mavros')),
        ),

        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            output='log',
            condition=UnlessCondition(LaunchConfiguration('rviz')),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('voris_description'),
                                      'launch', 'voris_visualize.launch.py'])),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(voris_bringup_dir, 'launch', 'sim_ipc_passive.launch.py')),
            launch_arguments={
                'namespace': 'Passive',
                'gazebo_bridge_file': LaunchConfiguration('gazebo_bridge_file'),
                'slam': LaunchConfiguration('slam'),
                'settings_file': LaunchConfiguration('settings_file'),
                'voc_file': LaunchConfiguration('voc_file'),
                'disparity': LaunchConfiguration('disparity'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('passive')),
        ),
    ])