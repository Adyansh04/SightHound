"""Starts the NervROS mission executor against a stack that is already up.

Starts nothing else: the adapter, Nav2 and canopy come from their own launch files.

    ros2 launch sighthound_orchestration nervros_executor.launch.py use_sim_time:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Starts nervros_executor with its parameter file."""
    share = FindPackageShare("sighthound_orchestration")

    # No `name=`: the executable names its node, and a second node of its own beside it.
    executor = Node(
        package="sighthound_orchestration",
        executable="nervros_executor",
        output="screen",
        parameters=[
            PathJoinSubstitution([share, "config", "nervros_executor.yaml"]),
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                choices=["true", "false"],
                description="true against the simulator (/clock), false on the robot.",
            ),
            executor,
        ]
    )
