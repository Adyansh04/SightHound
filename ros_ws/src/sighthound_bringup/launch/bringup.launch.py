"""The B2's stack against the simulator or the robot: description, adapter, odometry,
navigation and, with semantic_map:=true, canopy's semantic map of ladders, their local fits and the
inspection's evidence recorder; with vlm:=true the stance checker; with executor:=true the
mission executor NervROS runs missions through. Start the simulator (tests/sim/run.sh or
sim/sim.py) or the robot first, SAM 3.1 for the semantic map, and the model server for vlm.

    ros2 launch sighthound_bringup bringup.launch.py sim:=true mode:=mapping
    ros2 launch sighthound_bringup bringup.launch.py sim:=true mode:=localization map:=<map.yaml>
    ros2 launch sighthound_bringup bringup.launch.py sim:=true semantic_map:=true
    ros2 launch sighthound_bringup bringup.launch.py sim:=true semantic_map:=true executor:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(package: str, launch: str, condition=None, **arguments) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare(package), 'launch', launch]),
        launch_arguments={'use_sim_time': LaunchConfiguration('sim'), **arguments}.items(),
        condition=condition,
    )


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'sim',
                default_value='true',
                choices=['true', 'false'],
                description='true: against the simulator (use_sim_time); false: ' 'the robot',
            ),
            DeclareLaunchArgument(
                'motion_mode',
                default_value='',
                description="The controller the adapter waits for ('ai' on the B2); "
                'empty: no check, as in the simulator',
            ),
            DeclareLaunchArgument(
                'odometry',
                default_value='fast_lio',
                choices=['fast_lio', 'sport_mode', 'ground_truth'],
                description='Source of odom -> base_footprint (ground_truth: sim only)',
            ),
            DeclareLaunchArgument(
                'mode',
                default_value='mapping',
                choices=['mapping', 'localization', 'static'],
                description='mapping (slam_toolbox), localization (AMCL on map:=) '
                'or static (map -> odom fixed, map:= served; '
                'odometry:=ground_truth in the simulator only)',
            ),
            DeclareLaunchArgument(
                'map', default_value='', description='Saved map for localization'
            ),
            DeclareLaunchArgument(
                'nav', default_value='true', choices=['true', 'false'], description='Start Nav2'
            ),
            DeclareLaunchArgument(
                'nav2_params',
                default_value=PathJoinSubstitution(
                    [FindPackageShare('sighthound_navigation'), 'config', 'nav2_params.yaml']
                ),
                description="Nav2's parameters; another file tries another controller",
            ),
            DeclareLaunchArgument(
                'semantic_map',
                default_value='false',
                choices=['true', 'false'],
                description="Start canopy's world model with a SAM 3.1 detector per "
                'depth camera (sighthound_perception); needs SAM 3.1 '
                'running',
            ),
            DeclareLaunchArgument(
                'lidar_depth_cameras',
                default_value='front_optical',
                description='Colour cameras the semantic map uses with depth from '
                "the lidar (comma-separated); 'none' for the depth "
                'cameras alone',
            ),
            DeclareLaunchArgument(
                'world_model',
                default_value='true',
                choices=['true', 'false'],
                description="With semantic_map:=true, false leaves canopy's world "
                'model out (the ladder index and localizer stay)',
            ),
            DeclareLaunchArgument(
                'world_dir',
                default_value='',
                description='Where canopy saves and resumes the world; empty keeps ' 'it in memory',
            ),
            DeclareLaunchArgument(
                'vlm',
                default_value='false',
                choices=['true', 'false'],
                description='Start the stance checker (sighthound_vlm), which asks '
                'the vision model of its config about ladders the '
                'shape left unknown',
            ),
            DeclareLaunchArgument(
                'semantic_layer',
                default_value='false',
                choices=['true', 'false'],
                description="true: SAM 3.1's classes in the RGB-D cameras mark the "
                'costmaps (semantic_masks and the semantic layer); '
                "needs SAM 3.1's segment_objects and a stack image "
                'with the layer built',
            ),
            DeclareLaunchArgument(
                'executor',
                default_value='false',
                choices=['true', 'false'],
                description="Start NervROS's mission executor "
                '(sighthound_orchestration) for the agent',
            ),
            DeclareLaunchArgument(
                'front_end_params',
                default_value=PathJoinSubstitution(
                    [FindPackageShare('sighthound_bringup'), 'config', 'lidar_front_end_sim.yaml']
                ),
                description="The lidar cloud's field layout: the simulator's by default",
            ),
            include('sighthound_description', 'description.launch.py'),
            include(
                'sighthound_adapter',
                'adapter.launch.py',
                motion_mode=LaunchConfiguration('motion_mode'),
            ),
            include(
                'sighthound_localization',
                'localization.launch.py',
                odometry=LaunchConfiguration('odometry'),
                front_end_params=LaunchConfiguration('front_end_params'),
            ),
            include(
                'sighthound_navigation',
                'navigation.launch.py',
                mode=LaunchConfiguration('mode'),
                map=LaunchConfiguration('map'),
                nav=LaunchConfiguration('nav'),
                nav2_params=LaunchConfiguration('nav2_params'),
                semantic_layer=LaunchConfiguration('semantic_layer'),
            ),
            # SAM 3.1's classes in the RGB-D cameras, for the costmaps' semantic layer.
            include(
                'sighthound_perception',
                'semantic_masks.launch.py',
                condition=IfCondition(LaunchConfiguration('semantic_layer')),
            ),
            # Low obstacles from the depth cameras, for the costmaps' depth layer.
            include(
                'sighthound_perception',
                'floor_obstacles.launch.py',
                condition=IfCondition(LaunchConfiguration('nav')),
            ),
            include(
                'sighthound_perception',
                'semantic_map.launch.py',
                condition=IfCondition(LaunchConfiguration('semantic_map')),
                world_dir=LaunchConfiguration('world_dir'),
                world_model=LaunchConfiguration('world_model'),
                lidar_depth_cameras=LaunchConfiguration('lidar_depth_cameras'),
            ),
            # The inspection's evidence goes with the semantic map, whose ladders it is taken of.
            include(
                'sighthound_inspection',
                'inspection.launch.py',
                condition=IfCondition(LaunchConfiguration('semantic_map')),
            ),
            include(
                'sighthound_vlm', 'vlm.launch.py', condition=IfCondition(LaunchConfiguration('vlm'))
            ),
            include(
                'sighthound_orchestration',
                'nervros_executor.launch.py',
                condition=IfCondition(LaunchConfiguration('executor')),
            ),
        ]
    )
