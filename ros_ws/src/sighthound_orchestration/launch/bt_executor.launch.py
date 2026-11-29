"""Runs one behavior tree against a stack that is already up, then exits with its outcome.

Starts nothing else: the adapter, Nav2 and canopy come from their own launch files.

    ros2 launch sighthound_orchestration bt_executor.launch.py
    ros2 launch sighthound_orchestration bt_executor.launch.py tree:=missions/explore_site.xml \
        use_sim_time:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Starts sighthound_bt_executor on the tree the arguments name."""
    share = FindPackageShare("sighthound_orchestration")
    trees = PathJoinSubstitution([share, "trees"])

    # No `name=`: it would remap every node in the process, and the leaves' client nodes would all
    # become sighthound_bt_executor. The executable names itself.
    executor = Node(
        package="sighthound_orchestration",
        executable="sighthound_bt_executor",
        output="screen",
        parameters=[
            PathJoinSubstitution([share, "config", "sighthound_bt_executor.yaml"]),
            {
                # Built from the arguments, so they have no place in the config file.
                "tree_file": PathJoinSubstitution([trees, LaunchConfiguration("tree")]),
                "library_dir": PathJoinSubstitution([trees, "library"]),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "tree",
                default_value="missions/explore_site.xml",
                description="Tree to run, relative to the package's trees directory.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                choices=["true", "false"],
                description="true against the simulator (/clock), false on the robot.",
            ),
            executor,
        ]
    )
