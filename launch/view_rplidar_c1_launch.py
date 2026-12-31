#!/usr/bin/env python3

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    driver = Path(__file__).with_name('rplidar_c1_launch.py')
    share = Path(get_package_share_directory('rplidar_ros'))
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(driver))),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=[
                '-d', str(share / 'rviz' / 'rplidar_ros.rviz'),
                '-f', LaunchConfiguration('frame_id'),
            ],
            remappings=[('/scan', LaunchConfiguration('topic_name'))],
            output='screen',
        ),
    ])

