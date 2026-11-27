"""The B2's odometry: the lidar front end (driver cloud to /lidar/points, the body removed),
FAST-LIO2, and odom -> base_footprint -> base_link from FAST-LIO2, sport mode or the simulator's
truth. Needs the description (TF of the legs and the lidar mount) and the adapter (/imu).

    ros2 launch sighthound_localization localization.launch.py odometry:=fast_lio
    ros2 launch sighthound_localization localization.launch.py odometry:=ground_truth
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def config(name: str) -> PathJoinSubstitution:
    return PathJoinSubstitution([FindPackageShare('sighthound_localization'), 'config', name])


def generate_launch_description() -> LaunchDescription:
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    odometry = LaunchConfiguration('odometry')
    # A full base state for the sport_mode and ground_truth sources.
    base_state = PythonExpression(["'/sim/ground_truth/odom' if '", odometry,
                                   "' == 'ground_truth' else '/adapter/sport_odom'"])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false'],
                              description='true against the simulator (/clock), false on the robot'),
        DeclareLaunchArgument('odometry', default_value='fast_lio',
                              choices=['fast_lio', 'sport_mode', 'ground_truth'],
                              description='Where odom -> base_footprint comes from; ground_truth '
                                          'is simulation only, to rule the odometry out of a fault'),
        DeclareLaunchArgument('cloud', default_value='/rslidar_points',
                              description="The lidar driver's cloud (the sensor profile's topic)"),
        DeclareLaunchArgument('front_end_params', default_value=config('lidar_front_end.yaml'),
                              description="lidar_front_end's parameters: the driver's field layout"),
        Node(package='sighthound_localization', executable='lidar_front_end',
             name='lidar_front_end', output='screen',
             parameters=[LaunchConfiguration('front_end_params'), sim_time],
             remappings=[('cloud_in', LaunchConfiguration('cloud')),
                         ('cloud_out', '/lidar/points')]),
        # FAST-LIO's own camera_init -> body tree stays off /tf: a second root breaks TF.
        Node(package='fast_lio', executable='fastlio_mapping', name='fast_lio', output='screen',
             condition=LaunchConfigurationEquals('odometry', 'fast_lio'),
             parameters=[config('fast_lio_helios.yaml'), sim_time],
             remappings=[('/tf', '/fast_lio/tf'), ('/tf_static', '/fast_lio/tf_static'),
                         ('/Odometry', '/fast_lio/odometry'), ('/path', '/fast_lio/path')]),
        Node(package='sighthound_localization', executable='odometry_publisher',
             name='odometry_publisher', output='screen',
             parameters=[config('odometry_publisher.yaml'), sim_time,
                         {'odometry_source': odometry, 'autostart': True}],
             remappings=[('~/lidar_odometry', '/fast_lio/odometry'), ('~/imu', '/imu'),
                         ('~/base_state', base_state), ('~/odom', '/odom')]),
    ])
