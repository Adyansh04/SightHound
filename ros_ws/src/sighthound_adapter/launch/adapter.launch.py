"""Starts the robot adapter, the only client of the B2's sport API.

    ros2 launch sighthound_adapter adapter.launch.py use_sim_time:=true
    ros2 action send_goal /adapter/set_posture sighthound_msgs/action/SetPosture \
        "{preset: look_up}"
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                choices=['true', 'false'],
                description='true against the simulator (/clock), ' 'false on the robot',
            ),
            DeclareLaunchArgument(
                'cmd_vel',
                default_value='/cmd_vel',
                description='The velocity topic the adapter obeys (the collision '
                "monitor's output when Nav2 runs)",
            ),
            DeclareLaunchArgument(
                'motion_mode',
                default_value='',
                description='The controller the robot must run before the adapter '
                "sends it anything but StopMove ('ai' on the B2); "
                'empty: no check, as in the simulator',
            ),
            Node(
                package='sighthound_adapter',
                executable='adapter',
                name='adapter',
                output='screen',
                parameters=[
                    PathJoinSubstitution(
                        [
                            FindPackageShare('sighthound_adapter'),
                            'config',
                            'adapter.yaml',
                        ]
                    ),
                    {
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                        'motion_mode': LaunchConfiguration('motion_mode'),
                    },
                ],
                remappings=[('cmd_vel', LaunchConfiguration('cmd_vel'))],
            ),
        ]
    )
