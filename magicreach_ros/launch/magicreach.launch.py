from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_arm = LaunchConfiguration("default_arm")
    launch_rviz = LaunchConfiguration("launch_rviz")

    rviz_cfg = PathJoinSubstitution([
        FindPackageShare("magicreach_ros"), "rviz", "magicreach.rviz"
    ])

    return LaunchDescription([
        DeclareLaunchArgument("default_arm", default_value="kuka-lbr-med-7"),
        DeclareLaunchArgument("launch_rviz", default_value="false"),
        Node(
            package="magicreach_ros",
            executable="workspace_node",
            name="magicreach_workspace_node",
            output="screen",
            parameters=[{"default_arm": default_arm}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_cfg],
            condition=IfCondition(launch_rviz),
        ),
    ])
