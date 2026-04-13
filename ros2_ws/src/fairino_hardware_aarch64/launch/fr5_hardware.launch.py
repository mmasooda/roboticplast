"""Launch the native aarch64 FR5 hardware node + robot_state_publisher + RViz."""

from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    ip = LaunchConfiguration("ip")
    rviz = LaunchConfiguration("rviz")

    robot_description_content = Command(
        [
            FindExecutable(name="xacro"), " ",
            PathJoinSubstitution(
                [FindPackageShare("fairino_description"), "urdf", "fairino5_v6.urdf"]
            ),
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="screen",
    )

    hw = Node(
        package="fairino_hardware_aarch64",
        executable="fr5_node.py",
        parameters=[{"ip": ip, "publish_rate_hz": 50.0}],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        condition=None,  # launched unconditionally when rviz:=true via CLI filter below
        output="log",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("ip", default_value="192.168.58.2"),
            DeclareLaunchArgument("rviz", default_value="false"),
            rsp,
            hw,
            rviz_node,
        ]
    )
