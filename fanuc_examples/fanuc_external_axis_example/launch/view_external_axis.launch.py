# SPDX-FileCopyrightText: 2026, FANUC America Corporation
# SPDX-FileCopyrightText: 2026, FANUC CORPORATION
#
# SPDX-License-Identifier: Apache-2.0

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "robot_model",
            description="The robot model to visualize (required)",
            choices=[
                "crx10ia",
                "crx10ia_l",
                "crx10ia_lp",
                "crx20ia_l",
                "crx30ia",
                "crx5ia",
                "crx3ia",
            ],
        ),
    ]
    robot_model = LaunchConfiguration("robot_model")

    description_file = PathJoinSubstitution(
        [
            FindPackageShare("fanuc_external_axis_example"),
            "urdf",
            PythonExpression(["'", robot_model, ".urdf.xacro'"]),
        ]
    )

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            description_file,
            " ",
            "use_mock:=true",
            " ",
            "robot_ip:=127.0.0.1",
            " ",
            "robot_model:=",
            robot_model,
            " ",
        ]
    )

    rviz_file = os.path.join(
        get_package_share_directory("fanuc_crx_description"),
        "rviz",
        "view_crx.rviz",
    )

    joint_state_publisher_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
    )
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[{"robot_description": robot_description_content}],
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="both",
        arguments=["--display-config", rviz_file],
    )

    nodes_to_start = [
        joint_state_publisher_node,
        robot_state_publisher_node,
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + nodes_to_start)
