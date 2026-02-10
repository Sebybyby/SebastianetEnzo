#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    sjtu_bringup = get_package_share_directory("sjtu_drone_bringup")

    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        sjtu_bringup, "launch", "sjtu_drone_bringup.launch.py"
                    )
                )
            ),
            Node(
                package="drone_square",
                executable="box_spawner",
                name="box_spawner",
                output="screen",
                parameters=[
                    {
                        "count": 4,
                        "use_fixed": True,
                        "fixed_positions": [
                            -2.5, 2.5,
                            2.5, 2.5,
                            2.5, -2.5,
                            -2.5, -2.5
                        ],
                        "size_x": 1.0,
                        "size_y": 1.0,
                        "size_z": 0.4,
                        "z_base": 0.0,
                        "seed": -1,
                        "boxes_topic": "/boxes/poses",
                    }
                ],
            ),
            Node(
                package="drone_square",
                executable="pylon_spawner",
                name="pylon_spawner",
                output="screen",
                parameters=[
                    {
                        "count": 3,
                        "use_fixed": True,
                        "fixed_positions": [
                            0.0, 2.0,
                            2.5, 0.0,
                            0.0, -2.5
                        ],
                        "height": 3.0,
                        "radius": 0.2,
                        "z_base": 0.0,
                        "pylons_topic": "/pylons/poses",
                    }
                ],
            ),
        ]
    )
