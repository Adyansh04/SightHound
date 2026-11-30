"""The stack on the robot's Orin (scripts/robot_stack.sh): its sensor drivers
(robot_sensors.launch.py) and bringup.launch.py with sim:=false and the lidar driver's field
layout (sighthound_localization's config/lidar_front_end.yaml). bringup's other arguments pass
through.

    ros2 launch sighthound_bringup robot.launch.py
    ros2 launch sighthound_bringup robot.launch.py mode:=localization map:=<map.yaml>
    ros2 launch sighthound_bringup robot.launch.py motion_mode:=normal
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    launch = PathJoinSubstitution([FindPackageShare('sighthound_bringup'), 'launch'])
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'motion_mode',
                default_value='ai',
                description="The controller the adapter waits for: ai (the B2's learned gait, the "
                "vendor's default) or normal (Unitree's classic gait, which takes "
                "posture calls); the adapter's ~/select_normal switches, the robot lying",
            ),
            IncludeLaunchDescription(PathJoinSubstitution([launch, 'robot_sensors.launch.py'])),
            IncludeLaunchDescription(
                PathJoinSubstitution([launch, 'bringup.launch.py']),
                launch_arguments={
                    'sim': 'false',
                    'motion_mode': LaunchConfiguration('motion_mode'),
                    'front_end_params': PathJoinSubstitution(
                        [
                            FindPackageShare('sighthound_localization'),
                            'config',
                            'lidar_front_end.yaml',
                        ]
                    ),
                }.items(),
            ),
        ]
    )
