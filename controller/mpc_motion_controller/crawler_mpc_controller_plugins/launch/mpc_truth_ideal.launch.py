# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    mpc_share = get_package_share_directory("crawler_mpc_controller_plugins")
    robot_share = get_package_share_directory("crawler_sim_ros")

    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="floor_ideal"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("rtf", default_value="1.0"),
        DeclareLaunchArgument("seed", default_value="42"),

        Node(
            package="crawler_sim_ros",
            executable="crawler_sim_node",
            name="crawler_sim",
            output="screen",
            parameters=[{
                "config_files": ["controller_test.yaml"],
                "scenario": LaunchConfiguration("scenario"),
                "real_time_factor": LaunchConfiguration("rtf"),
                "seed": LaunchConfiguration("seed"),
                "start_after_topic": "none",
                "cmd_vel_interface": "ideal",
            }],
        ),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="log",
            parameters=[{
                "robot_description": Command([
                    "xacro ",
                    f"{robot_share}/urdf/crawler.urdf.xacro",
                ]),
                "use_sim_time": True,
            }],
        ),

        Node(
            package="block_plugin_engine",
            executable="block_plugin_engine",
            name="block_plugin_engine",
            output="screen",
            parameters=[{
                "config_file": (
                    f"{mpc_share}/config/mpc_truth_ideal.yaml"
                ),
                "autostart": True,
            }],
        ),

        Node(
            package="rviz2",
            executable="rviz2",
            output="log",
            condition=IfCondition(LaunchConfiguration("rviz")),
            arguments=[
                "-d",
                f"{robot_share}/rviz/crawler_hull.rviz",
            ],
            parameters=[{"use_sim_time": True}],
        ),
    ])
