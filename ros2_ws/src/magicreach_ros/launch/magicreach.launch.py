"""Launch MagicReach ROS 2 Workspace Analyzer + robot_state_publisher + optional RViz2."""

from __future__ import annotations

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from magicreach_ros.engine_bridge import export_urdf


def _launch_setup(context, *_args, **_kwargs):
    arm_id = LaunchConfiguration("arm_id").perform(context)
    urdf_path = LaunchConfiguration("urdf_path").perform(context)
    approach_mode = LaunchConfiguration("approach_mode").perform(context)
    payload_kg = float(LaunchConfiguration("payload_kg").perform(context))
    launch_rviz = LaunchConfiguration("launch_rviz").perform(context).lower() == "true"

    if urdf_path and os.path.exists(urdf_path):
        robot_description = Path(urdf_path).read_text(encoding="utf-8")
    else:
        robot_description = export_urdf(arm_id)

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="magicreach_ros",
            executable="workspace_node",
            name="magicreach_workspace_node",
            output="screen",
            parameters=[
                {
                    "arm_id": arm_id,
                    "urdf_path": urdf_path,
                    "approach_mode": approach_mode,
                    "payload_kg": payload_kg,
                }
            ],
        ),
    ]

    if launch_rviz:
        pkg_share = get_package_share_directory("magicreach_ros")
        rviz_cfg = os.path.join(pkg_share, "rviz", "magicreach.rviz")
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_cfg],
            )
        )

    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "arm_id",
                default_value="ur5e",
                description="Built-in MagicReach arm ID (e.g. ur5e, kuka-lbr-med-7, seeed-rebot-b601, lerobot-so101)",
            ),
            DeclareLaunchArgument(
                "urdf_path",
                default_value="",
                description="Optional path to a custom .urdf file overriding arm_id",
            ),
            DeclareLaunchArgument(
                "approach_mode",
                default_value="top-down",
                description="Approach orientation mode: top-down | horizontal-x | horizontal-y | bottom-up | any",
            ),
            DeclareLaunchArgument(
                "payload_kg",
                default_value="1.2",
                description="End-effector payload weight in kg",
            ),
            DeclareLaunchArgument(
                "launch_rviz",
                default_value="false",
                description="Launch RViz2 preconfigured with RobotModel + /magicreach/workspace_markers",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
