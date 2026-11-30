"""The B2's navigation: the cloud flattened to /scan, map -> odom from slam_toolbox (mapping),
map_server + AMCL (localization on a saved map) or a fixed identity (static: the simulator's
ground-truth odometry, for tests that teleport the robot), and with nav:=true Nav2 and its
collision monitor. Needs /lidar/points and odom -> base_footprint (sighthound_localization).

    ros2 launch sighthound_navigation navigation.launch.py mode:=mapping nav:=true
    ros2 launch sighthound_navigation navigation.launch.py mode:=localization \
        map:=/path/to/map.yaml nav:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, TimerAction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# slam_toolbox is a LifecycleNode on Jazzy and comes up unconfigured: its manager comes after it.
MANAGER_DELAY_S = 2.0


def config(name: str) -> PathJoinSubstitution:
    """The path of a file in this package's config directory."""
    return PathJoinSubstitution([FindPackageShare('sighthound_navigation'), 'config', name])


def generate_launch_description() -> LaunchDescription:
    """Starts the scan, the localization of the chosen mode and, with nav:=true, Nav2."""
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    nav2 = LaunchConfiguration('nav2_params')
    # The semantic layer's file over the costmaps' own, or the main file again (no change).
    semantic = PythonExpression(
        [
            "'",
            config('nav2_semantic.yaml'),
            "' if '",
            LaunchConfiguration('semantic_layer'),
            "' == 'true' else '",
            nav2,
            "'",
        ]
    )
    bt = {
        'default_nav_to_pose_bt_xml': config('navigate_to_pose.xml'),
        'default_nav_through_poses_bt_xml': config('navigate_through_poses.xml'),
    }

    def server(
        package: str,
        executable: str,
        name: str,
        extra: tuple = (),
        remappings: tuple = (),
    ) -> Node:
        """A Nav2 server on the main parameter file, uncomposed."""
        return Node(
            package=package,
            executable=executable,
            name=name,
            output='screen',
            parameters=[nav2, sim_time, *extra],
            remappings=list(remappings),
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                choices=['true', 'false'],
                description='true against the simulator (/clock), false on the robot',
            ),
            DeclareLaunchArgument(
                'mode',
                default_value='mapping',
                choices=['mapping', 'localization', 'static'],
                description='mapping: slam_toolbox builds the map and owns map -> '
                'odom; localization: AMCL on the saved map:=...; '
                'static: map -> odom fixed at identity and map:= '
                'served as is (simulator, odometry:=ground_truth, '
                'for tests that teleport the robot)',
            ),
            DeclareLaunchArgument(
                'map',
                default_value='',
                description='The saved map (map.yaml) for mode:=localization, or '
                'for mode:=static (optional there)',
            ),
            DeclareLaunchArgument(
                'nav',
                default_value='true',
                choices=['true', 'false'],
                description='Start Nav2 and the collision monitor',
            ),
            DeclareLaunchArgument(
                'nav2_params',
                default_value=config('nav2_params.yaml'),
                description="Nav2's parameters; another file tries another " 'controller',
            ),
            DeclareLaunchArgument(
                'semantic_layer',
                default_value='false',
                choices=['true', 'false'],
                description='true adds the semantic segmentation layer to both '
                'costmaps (config/nav2_semantic.yaml), fed by '
                "sighthound_perception's semantic_masks; needs a stack "
                'image with the layer built',
            ),
            Node(
                package='pointcloud_to_laserscan',
                executable='pointcloud_to_laserscan_node',
                name='pointcloud_to_laserscan',
                output='screen',
                parameters=[config('scan.yaml'), sim_time],
                remappings=[('cloud_in', '/lidar/points'), ('scan', '/scan')],
            ),
            GroupAction(
                condition=LaunchConfigurationEquals('mode', 'mapping'),
                actions=[
                    Node(
                        package='slam_toolbox',
                        executable='async_slam_toolbox_node',
                        name='slam_toolbox',
                        output='screen',
                        parameters=[config('slam_mapping.yaml'), sim_time],
                    ),
                    TimerAction(
                        period=MANAGER_DELAY_S,
                        actions=[
                            Node(
                                package='nav2_lifecycle_manager',
                                executable='lifecycle_manager',
                                name='lifecycle_manager_slam',
                                output='screen',
                                parameters=[config('slam_mapping.yaml'), sim_time],
                            )
                        ],
                    ),
                ],
            ),
            GroupAction(
                condition=LaunchConfigurationEquals('mode', 'localization'),
                actions=[
                    Node(
                        package='nav2_map_server',
                        executable='map_server',
                        name='map_server',
                        output='screen',
                        parameters=[
                            config('localization.yaml'),
                            sim_time,
                            {'yaml_filename': LaunchConfiguration('map')},
                        ],
                    ),
                    Node(
                        package='nav2_amcl',
                        executable='amcl',
                        name='amcl',
                        output='screen',
                        parameters=[config('localization.yaml'), sim_time],
                    ),
                    Node(
                        package='nav2_lifecycle_manager',
                        executable='lifecycle_manager',
                        name='lifecycle_manager_localization',
                        output='screen',
                        parameters=[config('localization.yaml'), sim_time],
                    ),
                ],
            ),
            # Ground-truth odometry never drifts, so the map frame is the odom frame: slam_toolbox
            # and AMCL cannot follow a robot teleported across the site.
            GroupAction(
                condition=LaunchConfigurationEquals('mode', 'static'),
                actions=[
                    Node(
                        package='tf2_ros',
                        executable='static_transform_publisher',
                        name='map_to_odom',
                        output='screen',
                        parameters=[sim_time],
                        arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
                    ),
                    GroupAction(
                        condition=IfCondition(
                            PythonExpression(["'", LaunchConfiguration('map'), "' != ''"])
                        ),
                        actions=[
                            Node(
                                package='nav2_map_server',
                                executable='map_server',
                                name='map_server',
                                output='screen',
                                parameters=[
                                    config('localization.yaml'),
                                    sim_time,
                                    {'yaml_filename': LaunchConfiguration('map')},
                                ],
                            ),
                            Node(
                                package='nav2_lifecycle_manager',
                                executable='lifecycle_manager',
                                name='lifecycle_manager_static_map',
                                output='screen',
                                parameters=[
                                    sim_time,
                                    {'autostart': True, 'node_names': ['map_server']},
                                ],
                            ),
                        ],
                    ),
                ],
            ),
            # Uncomposed: composed, the nested costmap parameters never arrive.
            GroupAction(
                condition=IfCondition(LaunchConfiguration('nav')),
                actions=[
                    server(
                        'nav2_map_server',
                        'costmap_filter_info_server',
                        'costmap_filter_info_server',
                    ),
                    server(
                        'nav2_controller',
                        'controller_server',
                        'controller_server',
                        extra=[semantic],
                        remappings=[('cmd_vel', '/cmd_vel_raw'), ('odom', '/odom')],
                    ),
                    server('nav2_planner', 'planner_server', 'planner_server', extra=[semantic]),
                    server(
                        'nav2_behaviors',
                        'behavior_server',
                        'behavior_server',
                        remappings=[('cmd_vel', '/cmd_vel_raw')],
                    ),
                    server('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', extra=[bt]),
                    server('nav2_collision_monitor', 'collision_monitor', 'collision_monitor'),
                    server(
                        'nav2_lifecycle_manager',
                        'lifecycle_manager',
                        'lifecycle_manager_navigation',
                    ),
                ],
            ),
        ]
    )
