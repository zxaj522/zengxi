"""Lidar nav entry point: no-truth localization, mission and velocity guard.

Start exam_sim separately, then this launch.  The formal map is read from
zengqian_lidar/maps/maze.yaml; it is never modified by this launch.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    map_yaml = LaunchConfiguration('map_yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'map_yaml',
            default_value=os.path.expanduser(
                '~/rc2027_exam/zengqian_lidar/maps/maze.yaml')),
        Node(
            package='rc2027_exam',
            executable='student_lidar_localization',
            name='student_lidar_localization',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'map_yaml': map_yaml,
                'initial_pose': [0.0, 0.0, 0.0],
            }],
        ),
        Node(
            package='rc2027_exam',
            executable='student_lidar_mission',
            name='student_lidar_mission',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='rc2027_exam',
            executable='student_lidar_velocity_guard',
            name='student_lidar_velocity_guard',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='rc2027_exam',
            executable='student_lidar_map_cloud',
            name='student_lidar_map_cloud',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
    ])
