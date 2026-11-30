"""The stance checker: a vision-language model's stance for ladders whose shape left it unknown.

    ros2 launch sighthound_vlm vlm.launch.py use_sim_time:=true

The model is config/stance_checker.yaml's provider: OpenAI's API, or a local model server where
the GPU is (llama.cpp with Qwen3.5-9B on 127.0.0.1:18081).
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SHARE = Path(get_package_share_directory('sighthound_vlm'))


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                choices=['true', 'false'],
                description='true: time from /clock, as in the simulator',
            ),
            Node(
                package='sighthound_vlm',
                executable='stance_checker',
                name='stance_checker',
                output='screen',
                parameters=[
                    str(SHARE / 'config' / 'stance_checker.yaml'),
                    {
                        'use_sim_time': ParameterValue(
                            LaunchConfiguration('use_sim_time'), value_type=bool
                        )
                    },
                ],
            ),
        ]
    )
