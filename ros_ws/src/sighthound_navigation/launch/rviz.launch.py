"""RViz with the B2's navigation view: the map, the cloud, the costmaps, the plan and Nav2's
panel (config:=navigation), or slam_toolbox's panel and pose graph while mapping
(config:=mapping). Runs on any machine on the robot's (or the simulator's) DDS network:

    ros2 launch sighthound_navigation rviz.launch.py config:=mapping use_sim_time:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Starts RViz with the navigation or the mapping view."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'config',
                default_value='navigation',
                choices=['navigation', 'mapping'],
                description='navigation: on a saved map with AMCL; mapping: '
                'slam_toolbox building the map',
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                choices=['true', 'false'],
                description='true against the simulator',
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=[
                    '-d',
                    PathJoinSubstitution(
                        [
                            FindPackageShare('sighthound_navigation'),
                            'rviz',
                            [LaunchConfiguration('config'), '.rviz'],
                        ]
                    ),
                ],
                parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            ),
        ]
    )
